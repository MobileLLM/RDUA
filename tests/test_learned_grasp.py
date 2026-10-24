"""Verify learned grasp generation and argument validation."""

from copy import deepcopy
from dataclasses import replace

import numpy as np

from controller.agents.models import AgentResponseError
from controller.tools.geometry import compose
from controller.tools.manipulation import ManipulationTools
from controller.tools.motion.move_to import resolve_target
from controller.tools.protocol import ToolError
from tests.support import manipulation as fixtures


class LearnedGraspTests(fixtures.ManipulationTestCase):
    def setUp(self):
        super().setUp()
        self.reference = self.tools.artifacts.store_points(
            [[0, 0, 0]] * 32,
            frame_id="camera",
            world_from_object=fixtures.translated(1, 2, 3),
        )

        self.scene_reference = self.tools.artifacts.store_points(
            [[1, 2, 4]] * 32, frame_id="world", world_from_object=fixtures.IDENTITY
        )

    def test_raw_predictions_use_model_sampling_counts(self):
        self.respond(
            "/v1/grasps",
            {
                "frame_id": "camera",
                "grasps": [
                    {"pose": fixtures.translated(0, 0, 0), "confidence": 0.9},
                ],
            },
        )
        result = (
            self.execution(
                "grasp",
                {
                    "points_ref": self.reference,
                    "scene_points_ref": self.scene_reference,
                    "num_grasps": 8,
                    "top_k": 4,
                },
            )
            .advance(fixtures.obs())
            .result
        )
        self.assertEqual(result.status, "success")
        path, body = self.requests[-1]
        self.assertEqual(path, "/v1/grasps")
        self.assertEqual(body["num_grasps"], 8)
        self.assertEqual(body["top_k"], 4)
        self.assertTrue(body["filter_collisions"])
        self.assertIn("scene_pc", body)
        self.assertEqual(
            result.output["grasps"][0]["world_tool_pose"]["position"], [1.0, 2.0, 2.9]
        )

    def test_removed_arguments_rejected_by_registry_and_direct_calls(self):
        for key, value in (
            ("filter_collisions", False),
            ("filter_collisions", True),
            ("strategy", "learned"),
            ("strategy", "axis_aligned_box"),
            ("constraints", {}),
            ("approach_depth", 0.01),
            ("approach_direction_world", [0, 0, 1]),
            ("closing_axis_world", [1, 0, 0]),
            ("contact_offset_world", [0, 0, 0.01]),
        ):
            args = {
                "points_ref": self.reference,
                "scene_points_ref": self.scene_reference,
                key: value,
            }
            with self.subTest(key=key, value=value):
                with self.assertRaises(AgentResponseError):
                    self.execution("grasp", args)
                with self.assertRaisesRegex(ToolError, "Unsupported grasp arguments"):
                    self.tools.grasp(args)
        self.client.request.assert_not_called()

    def test_calibration_and_scene_do_not_filter_refine_or_reorder_predictions(self):
        tools = ManipulationTools(
            replace(
                self.config,
                grasp_contact_center=[0, 0, 0.1034],
                grasp_max_width=0.08,
                grasp_collision_boxes=[{"min": [-1, -1, -1], "max": [1, 1, 1]}],
            ),
            client=self.client,
        )
        cloud = [
            [x, y, 0.12] for x in np.linspace(-0.03, 0.03, 8) for y in (-0.003, 0.003)
        ] * 2
        reference = tools.artifacts.store_points(
            cloud, frame_id="camera", world_from_object=fixtures.translated(1, 2, 3)
        )
        predictions = [
            {"pose": fixtures.translated(0, 0, 0), "confidence": 0.99},
            {"pose": fixtures.translated(0, 0, 0.02), "confidence": 0.8},
            {"pose": fixtures.translated(0, 0, 0.025), "confidence": 0.7},
        ]
        original = deepcopy(predictions)
        self.respond("/v1/grasps", {"frame_id": "camera", "grasps": predictions})
        from controller.tools.grasping.predict_grasp import grasp

        scene = tools.artifacts.store_points(
            [[1, 2, 4]] * 32, frame_id="world", world_from_object=fixtures.IDENTITY
        )
        result = grasp(
            tools, {"points_ref": reference, "scene_points_ref": scene}, fixtures.obs()
        )
        candidates = result.output["grasps"]
        self.assertEqual([item["prediction_index"] for item in candidates], [0, 1, 2])
        self.assertEqual(predictions, original)
        self.assertEqual(result.output["candidate_order"], "model_order")
        self.assertNotIn("filter_diagnostics", result.output)
        for candidate, prediction in zip(candidates, predictions, strict=True):
            self.assertEqual(candidate["pose"], prediction["pose"])
            self.assertEqual(candidate["confidence"], prediction["confidence"])
            self.assertNotIn("observed_contact_support", candidate)
            self.assertNotIn("refined", candidate)
        self.assertEqual(self.requests[-1][1]["top_k"], 16)
        target = resolve_target(
            tools, {"grasp_ref": result.output["grasp_ref"], "grasp_index": 0}
        )
        self.assertEqual(target, candidates[0]["world_tool_pose"])
        self.assertEqual(candidates[0]["pose"], predictions[0]["pose"])

    def test_rotated_frames_preserve_raw_pose_and_contact_handoff(self):
        prediction = {
            "position": [0, 0, 0],
            "quaternion_wxyz": [2**-0.5, 0, 2**-0.5, 0],
        }
        frame = {"position": [1, 2, 3], "quaternion_wxyz": [2**-0.5, 0, 0, 2**-0.5]}
        reference = self.tools.artifacts.store_points(
            [[0.1234, 0, 0]] * 32, frame_id="camera", world_from_object=frame
        )
        self.respond(
            "/v1/grasps",
            {
                "frame_id": "camera",
                "grasps": [
                    {"pose": prediction, "confidence": 0.9},
                ],
            },
        )
        result = self.tools.grasp(
            {"points_ref": reference, "scene_points_ref": self.scene_reference}
        )
        item = result.output["grasps"][0]
        self.assertEqual(item["pose"], prediction)
        np.testing.assert_allclose(item["world_grasp_pose"]["position"], [1, 2, 3])
        args = {"grasp_ref": result.output["grasp_ref"], "grasp_index": 0}
        target = resolve_target(self.tools, args)
        approach = resolve_target(self.tools, {**args, "pregrasp_distance": 0.04})
        np.testing.assert_allclose(
            np.subtract(target["position"], approach["position"]),
            [0, 0.04, 0],
            atol=1e-12,
        )
        recovered = compose(target, self.tools.config.tool_from_grasp)
        np.testing.assert_allclose(
            recovered["position"], item["world_grasp_pose"]["position"]
        )

    def test_scene_is_transformed_to_model_input_frame(self):
        scene = self.tools.artifacts.store_points(
            [[1, 2, 4]] * 32, frame_id="world", world_from_object=fixtures.IDENTITY
        )
        self.respond("/v1/grasps", {"frame_id": "camera", "grasps": []})
        self.tools.grasp(
            {
                "points_ref": self.reference,
                "scene_points_ref": scene,
                "collision_threshold": 0.005,
            }
        )
        body = self.requests[-1][1]
        np.testing.assert_allclose(body["scene_pc"], [[0, 0, 1]] * 32)
        self.assertTrue(body["filter_collisions"])
        self.assertEqual(body["collision_threshold"], 0.005)

    def test_filter_requires_explicit_scene(self):
        with self.assertRaisesRegex(ToolError, "requires scene_points_ref"):
            self.tools.grasp({"points_ref": self.reference})
        with self.assertRaises(AgentResponseError):
            self.execution("grasp", {"points_ref": self.reference})
        self.client.request.assert_not_called()

    def test_empty_predictions_report_error_without_fallback(self):
        self.respond("/v1/grasps", {"frame_id": "camera", "grasps": []})
        result = self.tools.grasp(
            {"points_ref": self.reference, "scene_points_ref": self.scene_reference}
        )
        self.assertEqual(result.status, "error")
        self.assertEqual(result.output["grasps"], [])
