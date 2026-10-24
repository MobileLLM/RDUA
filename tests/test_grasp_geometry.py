"""Grasp transforms and handoff to motion planning."""

import unittest

import numpy as np

from controller.agents.models import AgentResponseError
from controller.tools.geometry import compose, inverse
from tests.support.manipulation import (
    IDENTITY,
    ManipulationTestCase,
    obs,
    trajectory_response,
    translated,
)


class GraspGeometryTests(ManipulationTestCase):
    def test_reference_placement_preserves_grasp_offset_and_uses_world_clouds(self):
        # Two observed boxes in a translated camera frame. Placement must align
        # centers horizontally and the source bottom with the support top.
        corners = np.array(
            [
                [x, y, z]
                for x in [-0.025, 0.025]
                for y in [-0.025, 0.025]
                for z in [0, 0.05]
            ]
        )
        source = self.tools.artifacts.store_points(
            np.tile(corners, (4, 1)),
            frame_id="camera",
            world_from_object=translated(1, 2, 3),
        )
        support = self.tools.artifacts.store_points(
            np.tile(corners, (4, 1)),
            frame_id="camera",
            world_from_object=translated(1.2, 2.3, 3),
        )
        self.respond(
            "/v1/grasps",
            {
                "frame_id": "camera",
                "grasps": [
                    {"pose": translated(0.01, 0.02, 0.13), "confidence": 0.9},
                ],
            },
        )
        grasp = (
            self.execution("grasp", {"points_ref": source, "scene_points_ref": support})
            .advance(obs())
            .result.output
        )
        args = {"grasp_ref": grasp["grasp_ref"], "grasp_index": 0}
        approach = self.execution("move_to", {**args, "pregrasp_distance": 0.08})
        np.testing.assert_allclose(approach.final_pose["position"], [1.01, 2.02, 2.95])
        transport = self.execution(
            "move_to",
            {
                **args,
                "support_points_ref": support,
                "offset_world": [0, 0, 0.12],
            },
        )
        np.testing.assert_allclose(
            transport.final_pose["position"], [1.21, 2.32, 3.203]
        )
        self.assertEqual(transport.final_pose["quaternion_wxyz"], [1, 0, 0, 0])
        turned = self.execution(
            "move_to",
            {
                **args,
                "support_points_ref": support,
                "placement_yaw": np.pi / 2,
                "offset_world": [0.1, 0, 0.12],
            },
        )
        # Rotate about the source object center, then translate to the support.
        # Explicit world offsets remain in world axes after the turn.
        np.testing.assert_allclose(turned.final_pose["position"], [1.28, 2.31, 3.203])
        np.testing.assert_allclose(
            turned.final_pose["quaternion_wxyz"], [2**-0.5, 0, 0, 2**-0.5]
        )
        with self.assertRaises(AgentResponseError):
            self.execution("move_to", {**args, "placement_yaw": np.pi / 2})
        # Offsets must not mutate the stored grasp used by later descent/lift calls.
        np.testing.assert_allclose(
            self.tools.grasp_targets(grasp["grasp_ref"])[0]["position"],
            [1.01, 2.02, 3.03],
        )

    def test_sam_to_grasp_to_move_to_uses_refs_frames_and_measured_joints(self):
        self.respond("/v1/sam3", self.sam_response())
        self.respond(
            "/v1/grasps",
            {
                "frame_id": "front",
                "grasps": [
                    {
                        "pose": translated(0, 0, 1),
                        "confidence": 0.9,
                        "collision_status": "unchecked",
                    },
                ],
            },
        )
        self.respond(
            "/v1/trajectory/batch", {"trajectories": [trajectory_response(index=0)]}
        )
        segmentation = (
            self.execution("sam3", {"camera": "front", "text": "cup"})
            .advance(obs())
            .result
        )
        points_ref = segmentation.output["objects"][0]["points_ref"]
        grasp = (
            self.execution(
                "grasp",
                {
                    "points_ref": points_ref,
                    "scene_points_ref": segmentation.output["objects"][0][
                        "scene_points_ref"
                    ],
                    "top_k": 1,
                },
            )
            .advance(obs())
            .result
        )
        self.assertEqual(grasp.images[0].pixels.shape, (390, 960, 3))
        self.assertIn("front / XY, XZ, YZ", grasp.images[0].caption)
        self.assertEqual(self.requests[1][1]["frame_id"], "front")
        self.assertEqual(self.requests[1][1]["gripper_id"], "gloria_m")
        target = grasp.output["grasps"][0]["world_tool_pose"]
        np.testing.assert_allclose(target["position"], [0, 0, 2.9])
        result = (
            self.execution(
                "move_to",
                {
                    "grasp_ref": grasp.output["grasp_ref"],
                    "indices": [0],
                    "execute": False,
                },
            )
            .advance(obs(0.3))
            .result
        )
        self.assertEqual(result.status, "success")
        request = self.requests[2][1]
        self.assertEqual(request["current_joints"], {"shoulder": 0.3})
        self.assertEqual(request["final_poses"], [target])
        self.assertEqual(request["world_from_base"], self.config.world_from_base)
        self.assertEqual(request["session_id"], "session")

    def test_nonidentity_grasp_mount_and_object_rotations(self):
        quarter_turn = {
            "position": [1, 2, 3],
            "quaternion_wxyz": [np.sqrt(0.5), 0, 0, np.sqrt(0.5)],
        }
        transformed = compose(
            compose(quarter_turn, translated(1, 0, 0)), inverse(translated(0.1, 0, 0))
        )
        np.testing.assert_allclose(transformed["position"], [1, 2.9, 3])
        np.testing.assert_allclose(
            compose(quarter_turn, inverse(quarter_turn))["position"],
            [0, 0, 0],
            atol=1e-14,
        )

    def test_raw_point_cloud_requires_frame_and_applies_transform(self):
        scene = self.tools.artifacts.store_points(
            [[2, 0, 0]] * 32, frame_id="world", world_from_object=IDENTITY
        )
        self.respond(
            "/v1/grasps",
            {"frame_id": "object", "grasps": [{"pose": IDENTITY, "confidence": 1.0}]},
        )
        result = (
            self.execution(
                "grasp",
                {
                    "scene_points_ref": scene,
                    "points": [[0, 0, 0]] * 32,
                    "frame_id": "object",
                    "world_from_object": translated(1, 0, 0),
                },
            )
            .advance(obs())
            .result
        )
        np.testing.assert_allclose(
            result.output["grasps"][0]["world_tool_pose"]["position"], [1, 0, -0.1]
        )

    def test_no_grasp_is_an_error_result(self):
        scene = self.tools.artifacts.store_points(
            [[2, 0, 0]] * 32, frame_id="world", world_from_object=IDENTITY
        )
        self.respond("/v1/grasps", {"frame_id": "object", "grasps": []})
        result = (
            self.execution(
                "grasp",
                {
                    "scene_points_ref": scene,
                    "points": [[0, 0, 0]] * 32,
                    "frame_id": "object",
                    "world_from_object": IDENTITY,
                },
            )
            .advance(obs())
            .result
        )
        self.assertEqual(result.status, "error")


if __name__ == "__main__":
    unittest.main()
