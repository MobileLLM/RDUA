"""Verify learned grasp generation and argument validation."""

import unittest
from copy import deepcopy
from dataclasses import replace

import numpy as np

from controller.agents.models import AgentResponseError
from controller.tools.protocol import ToolError
from controller.tools.geometry import compose, rotation
from controller.tools.grasping.predict_grasp import contact_support
from controller.tools.manipulation import ManipulationTools
from controller.tools.motion.trajectory import resolve_target
from tests import test_manipulation_registry as fixtures


class LearnedGraspTests(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.ManipulationRegistryTests()
        self.fixture.setUp()
        self.tools = self.fixture.tools
        self.reference = self.tools.artifacts.store_points(
            [[0, 0, 0]] * 32, frame_id="camera",
            world_from_object=fixtures.translated(1, 2, 3))

    def test_default_and_explicit_learned_use_prediction_service(self):
        for strategy in ({}, {"strategy": "learned"}):
            with self.subTest(strategy=strategy):
                self.fixture.respond("/v1/grasps", {
                    "frame_id": "camera", "grasps": [
                        {"pose": fixtures.translated(0, 0, 0), "confidence": 0.9},
                    ],
                })
                result = self.fixture.execution("grasp", {
                    "points_ref": self.reference, "num_grasps": 8, "top_k": 4, **strategy,
                }).advance(fixtures.obs()).result
                self.assertEqual(result.status, "success")
                path, body = self.fixture.requests[-1]
                self.assertEqual(path, "/v1/grasps")
                self.assertEqual(body["num_grasps"], 8)
                self.assertEqual(body["top_k"], 4)
                self.assertEqual(result.output["grasps"][0]["world_tool_pose"]["position"],
                                 [1.0, 2.0, 2.9])

    def test_unknown_strategy_rejected_by_registry_and_direct_calls(self):
        for strategy in ("unknown", "body_center", "parallel_jaw"):
            args = {"points_ref": self.reference, "strategy": strategy}
            with self.subTest(strategy=strategy):
                with self.assertRaises(AgentResponseError):
                    self.fixture.execution("grasp", args)
                with self.assertRaisesRegex(ToolError, "Unknown grasp strategy"):
                    self.tools.grasp(args)
        self.fixture.client.request.assert_not_called()

    def test_direction_arguments_are_disallowed(self):
        for key in ("approach_direction_world", "closing_axis_world", "contact_offset_world"):
            args = {"points_ref": self.reference, key: [0, 0, 1]}
            with self.subTest(key=key):
                with self.assertRaises(AgentResponseError):
                    self.fixture.execution("grasp", args)
                with self.assertRaisesRegex(ToolError, "are not allowed"):
                    self.tools.grasp(args)
        self.fixture.client.request.assert_not_called()

    def test_empty_closing_region_is_ranked_after_supported_predictions(self):
        tools = ManipulationTools(replace(self.fixture.config,
            grasp_contact_center=[0, 0, .1034], grasp_max_width=.08), client=self.fixture.client)
        cloud = [[x, y, .12] for x in np.linspace(-.03, .03, 8) for y in (-.003, .003)] * 2
        reference = tools.artifacts.store_points(cloud, frame_id="camera",
                                                world_from_object=fixtures.translated(1, 2, 3))
        predictions = [
            {"pose": fixtures.translated(0, 0, 0), "confidence": .99},
            {"pose": fixtures.translated(0, 0, .02), "confidence": .8},
            {"pose": fixtures.translated(0, 0, .025), "confidence": .7},
        ]
        original = deepcopy(predictions)
        self.fixture.respond("/v1/grasps", {"frame_id": "camera", "grasps": predictions})
        result = tools.grasp({"points_ref": reference})
        candidates = result.output["grasps"]
        self.assertEqual([item["prediction_index"] for item in candidates], [1, 2, 0])
        self.assertEqual(predictions, original)
        self.assertTrue(candidates[0]["observed_contact_support"]["supported"])
        self.assertEqual(candidates[-1]["observed_contact_support"]["point_count"], 0)
        target = resolve_target(tools, {"grasp_ref": result.output["grasp_ref"], "grasp_index": 0})
        self.assertEqual(target, candidates[0]["world_tool_pose"])
        self.assertEqual(candidates[0]["pose"], predictions[1]["pose"])

    def test_depth_follows_tilted_approach_and_is_baked_into_reference(self):
        tools = ManipulationTools(replace(self.fixture.config,
            grasp_contact_center=[0, 0, .1034], grasp_max_width=.08), client=self.fixture.client)
        # Prediction's +Z is object +X; the cloud's rotation maps that to world +Y.
        prediction = {"position": [0, 0, 0], "quaternion_wxyz": [2**-.5, 0, 2**-.5, 0]}
        frame = {"position": [1, 2, 3], "quaternion_wxyz": [2**-.5, 0, 0, 2**-.5]}
        reference = tools.artifacts.store_points([[.1234, 0, 0]] * 32,
                                                frame_id="camera", world_from_object=frame)
        for depth, supported in ((0, False), (.02, True)):
            with self.subTest(depth=depth):
                self.fixture.respond("/v1/grasps", {"frame_id": "camera", "grasps": [
                    {"pose": prediction, "confidence": .9},
                ]})
                result = tools.grasp({"points_ref": reference, "approach_depth": depth})
                item = result.output["grasps"][0]
                np.testing.assert_allclose(item["world_grasp_pose"]["position"], [1, 2 + depth, 3])
                self.assertEqual(item["observed_contact_support"]["supported"], supported)
                self.assertEqual("contact_support_warning" in result.output, not supported)
                args = {"grasp_ref": result.output["grasp_ref"], "grasp_index": 0}
                target = resolve_target(tools, args)
                approach = resolve_target(tools, {**args, "pregrasp_distance": .04})
                np.testing.assert_allclose(np.subtract(target["position"], approach["position"]),
                                           [0, .04, 0], atol=1e-12)
                recovered = compose(target, tools.config.tool_from_grasp)
                np.testing.assert_allclose(recovered["position"], item["world_grasp_pose"]["position"])
                if depth:
                    self.assertEqual(item["predicted_pose"], prediction)
                self.assertNotIn("approach_depth", self.fixture.requests[-1][1])

    def test_contact_support_is_frame_invariant_and_rejects_lateral_misses(self):
        q = [2**-.5, 0, 2**-.5, 0]
        grasp = {"position": [1, 2, 3], "quaternion_wxyz": q}
        for local, supported in (([.03, 0, .1034], True), ([.07, 0, .1034], False),
                                 ([0, .03, .1034], False), ([0, 0, .1334], False)):
            points = [np.array(grasp["position"]) + rotation(q) @ local] * 32
            result = contact_support(points, grasp, [0, 0, .1034], .08)
            self.assertEqual(result["supported"], supported)

    def test_depth_validation(self):
        for depth in (-.01, .041, float("nan"), True):
            with self.subTest(depth=depth), self.assertRaisesRegex(ToolError, "approach_depth"):
                self.tools.grasp({"points_ref": self.reference, "approach_depth": depth})
        with self.assertRaisesRegex(ToolError, "only to learned"):
            self.tools.grasp({"points_ref": self.reference, "strategy": "axis_aligned_box", "approach_depth": .01})
        self.fixture.client.request.assert_not_called()


if __name__ == "__main__":
    unittest.main()
