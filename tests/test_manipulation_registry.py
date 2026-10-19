"""Real client request mapping and observation-only execution with fake services."""

import base64
from collections import deque
from copy import deepcopy
from dataclasses import replace
from io import BytesIO
import json
import unittest
from unittest.mock import Mock

from manipulation_tools.client import Client, ManipulationError, Result
from manipulation_tools.contracts import Grasps, Sam3Request, Sam3BatchRequest, Trajectory, TrajectoryBatch
import numpy as np
from PIL import Image

from controller.agents.models import AgentResponseError
from controller.tools.manipulation import ArtifactStore, ManipulationConfig, ManipulationTools, create_manipulation_registry
from controller.tools.geometry import compose, inverse, masked_points
from controller.vlm import VLMController
from controller.tools import ActionSequence, ToolDefinition, ToolError, ToolResult
from tests.test_vlm_controller import FakeActor, FakePlanner, finish, plan
from examples.experiments.cube_stack_vlm import ToolCheckAgents


IDENTITY = {"position": [0.0, 0.0, 0.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]}


def translated(*position):
    return {**IDENTITY, "position": list(position)}


def context():
    return {
        "description": "Move the cup", "max_steps": 20, "control_timestep": 0.1,
        "camera_ids": ["front"], "joint_ids": ["other", "arm/shoulder"],
        "actions": {
            "arm": {"ids": ["arm/gripper", "arm/shoulder"], "low": [-1.0, -1.0], "high": [1.0, 1.0],
                    "dtype": "float32", "joint_target_ranges": {"arm/shoulder": [-2.0, 2.0]}},
            "other_robot": {"ids": ["other"], "low": [-1.0], "high": [1.0], "dtype": "float32",
                            "joint_target_ranges": {"other": [-1.0, 1.0]}},
        },
    }


def obs(shoulder=0.0):
    return {
        "joint_position": np.array([0.5, shoulder]),
        "camera_rgb": {"front": np.full((8, 8, 3), 42, dtype=np.uint8)},
        "camera_depth": {"front": np.ones((8, 8))},
    }


def trajectory_response(targets=(0.1, 0.2), truncated=False, **overrides):
    return {
        "success": True, "action_chunk": [{"shoulder": value} for value in targets],
        "truncated": truncated, "control_frequency": 10, "total_steps": len(targets),
        "duration_seconds": len(targets) / 10, "collision_status": "clear",
        "scene_id": "scene", "scene_revision": "revision", **overrides,
    }


class ManipulationRegistryTests(unittest.TestCase):
    def test_motion_budget_rejects_long_plan_before_moving(self):
        tools = ManipulationTools(self.config, client=self.client)
        self.respond("/v1/trajectory", trajectory_response())
        execution = tools.registry.start("move_to", {"final_pose": IDENTITY, "max_steps": 1}, context())
        with self.assertRaisesRegex(ToolError, "exceeding the remaining motion cap"):
            execution.advance(obs())
        self.assertEqual(execution.action_steps, 0)

    def test_motion_budget_includes_settling_without_false_success(self):
        tools = ManipulationTools(self.config, client=self.client)
        self.respond("/v1/trajectory", trajectory_response((.1,)))
        execution = tools.registry.start("move_to", {"final_pose": IDENTITY, "max_steps": 2}, context())
        self.assertIsNotNone(execution.advance(obs()).joint_targets)
        self.assertIsNotNone(execution.advance(obs(.05)).joint_targets)
        result = execution.advance(obs(.05)).result
        self.assertEqual(result.status, "error")
        self.assertTrue(result.output["motion_budget_exhausted"])
        self.assertFalse(result.output["endpoint_reached"])
        self.assertEqual(result.output["action_steps"], 2)

    def test_explicit_clearance_tolerance_does_not_weaken_contact_default(self):
        tools = ManipulationTools(replace(self.config, tool_position_tolerance=.003), client=self.client)
        for extra, successful in [({"position_tolerance": .008}, True), ({}, False)]:
            self.respond("/v1/trajectory", trajectory_response((.1,)))
            execution = tools.registry.start("move_to", {"final_pose": IDENTITY, **extra}, context())
            initial = obs()
            initial["manipulation_obs"] = {"world_tool_pose": IDENTITY}
            execution.advance(initial)
            measured = obs(.1)
            measured["manipulation_obs"] = {"world_tool_pose": translated(.006, 0, 0)}
            tick = execution.advance(measured)
            self.assertEqual(tick.result is not None, successful)

    def test_explicit_pose_tolerance_requires_measured_pose(self):
        tools = ManipulationTools(self.config, client=self.client)
        execution = tools.registry.start("move_to", {
            "final_pose": IDENTITY, "position_tolerance": .008,
        }, context())
        with self.assertRaisesRegex(ToolError, "require measured"):
            execution.advance(obs())

    def test_depth_projection_excludes_background_at_mask_boundary(self):
        mask = np.zeros((12, 12), dtype=bool)
        mask[2:10, 2:10] = True
        depth = np.full((12, 12), 3.0)
        depth[3:9, 3:9] = 1.0
        calibration = {"resolution": [12, 12], "intrinsics": [[100, 0, 6], [0, 100, 6], [0, 0, 1]],
                       "world_from_camera": IDENTITY, "near_m": .01, "far_m": 10}
        points, _ = masked_points(depth, mask, calibration)
        self.assertEqual(len(points), 36)
        np.testing.assert_allclose(points[:, 2], 1)
        thin = np.zeros_like(mask)
        thin[2:10, 4:8] = True
        points, _ = masked_points(np.ones_like(depth), thin, calibration)
        self.assertEqual(len(points), 32)

    def test_stalled_endpoint_returns_early_without_weakening_tolerances(self):
        tools = ManipulationTools(replace(self.config, max_settle_steps=120), client=self.client)
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = tools.registry.start("move_to", {"final_pose": IDENTITY}, context())
        execution.advance(obs())
        for _ in range(10):
            tick = execution.advance(obs(.05))
        self.assertEqual(tick.result.status, "error")
        self.assertTrue(tick.result.output["stalled"])
        self.assertFalse(tick.result.output["endpoint_reached"])
        self.assertLess(execution.settle_steps, 120)

    def test_relative_trajectory_uses_fresh_pose_once_across_chunks(self):
        self.respond("/v1/trajectory", trajectory_response((0.1,), True),
                     trajectory_response((0.2,), False))
        execution = self.execution("move_to", {
            "from_current": True, "offset_world": [0, -0.3, 0.08], "cartesian": True,
        })
        first = obs() | {"manipulation_obs": {"world_tool_pose": translated(1, 2, 3)}}
        execution.advance(first)
        second = obs(0.1) | {"manipulation_obs": {"world_tool_pose": translated(1, 1.9, 3.02)}}
        execution.advance(second)
        for _, request in self.requests:
            np.testing.assert_allclose(request["final_pose"]["position"], [1, 1.7, 3.08])
            self.assertEqual(request["final_pose"]["quaternion_wxyz"], IDENTITY["quaternion_wxyz"])
            self.assertTrue(request["cartesian"])
        self.assertEqual(len(self.requests), 2)

    def test_relative_trajectory_requires_measurement_and_unambiguous_target(self):
        with self.assertRaises(ToolError):
            self.execution("move_to", {"from_current": True, "offset_world": [0, 0, .1]}).advance(obs())
        for args in ({"from_current": True},
                     {"from_current": True, "offset_world": [0, 0, .1], "final_pose": IDENTITY},
                     {"from_current": False, "offset_world": [0, 0, .1]}):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("move_to", args)
        self.client.request.assert_not_called()

    def setUp(self):
        self.requests = []
        self.responses = {}
        self.client = Client()
        self.client.request = Mock(side_effect=self.request)
        self.config = ManipulationConfig(
            kinematics_id="robot_model", gripper_id="gloria_m", joint_map={"shoulder": "arm/shoulder"},
            world_from_base=translated(1, 2, 3), tool_from_grasp=translated(0, 0, 0.1),
            scene_id="scene", session_id="session", max_settle_steps=2,
            camera_calibrations={"front": {
                "intrinsics": [[100, 0, 4], [0, 100, 4], [0, 0, 1]], "resolution": [8, 8],
                "world_from_camera": translated(0, 0, 2), "near_m": 0.01, "far_m": 10,
            }},
        )
        self.tools = ManipulationTools(self.config, client=self.client)

    def request(self, method, path, body=None):
        self.assertEqual(method, "POST")
        contracts = {"/v1/sam3": Sam3Request, "/v1/sam3/batch": Sam3BatchRequest, "/v1/grasps": Grasps, "/v1/trajectory": Trajectory, "/v1/trajectory/batch": TrajectoryBatch}
        contracts[path].model_validate(body)
        self.requests.append((path, deepcopy(body)))
        response = self.responses[path].popleft()
        if isinstance(response, Exception):
            raise response
        return Result(f"request_{len(self.requests)}", {"test": "1"}, deepcopy(response))

    def respond(self, path, *responses):
        self.responses[path] = deque(responses)

    def execution(self, name, args):
        # Retain direct coverage of internal helpers without exposing them to actors.
        if name in {"sam3", "multiview", "fuse_detections"}:
            from controller.tools.perception import sam3, multiview, perceive
            from controller.tools.registry import ToolRegistry
            definitions = {"sam3": sam3.definition, "multiview": multiview.definition,
                "fuse_detections": perceive.fuse_definition}
            return ToolRegistry([definitions[name](self.tools)]).start(name, args, context())
        return self.tools.registry.start(name, args, context())

    def sam_response(self):
        buffer = BytesIO()
        Image.fromarray(np.full((8, 8), 255, dtype=np.uint8)).save(buffer, format="PNG")
        return {
            "height": 8, "width": 8, "box_format": "xyxy_pixels", "mask_format": "png_base64",
            "objects": [{"box": [0, 0, 8, 8], "score": 0.9,
                         "mask": base64.b64encode(buffer.getvalue()).decode("ascii")}],
        }

    def test_registry_exposes_only_perceive_for_perception_and_rejects_unsafe_state_overrides(self):
        registry = create_manipulation_registry(self.config, client=self.client)
        self.assertEqual({item["name"] for item in registry.descriptions()}, {"grasp", "move_to", "perceive", "python"})
        for removed in ("sam3", "multiview", "fuse_detections", "ik", "trajectory"):
            with self.subTest(removed=removed), self.assertRaisesRegex(AgentResponseError, "Unknown tool"):
                registry.start(removed, {}, context())
        for name, args in [
            ("move_to", {"final_pose": IDENTITY, "current_joints": {"shoulder": 99}}),
            ("trajectory", {"final_pose": IDENTITY, "kinematics_id": "other"}),
            ("sam3", {"camera": "front", "text": "cup", "image": "invented"}),
            ("grasp", {"points": [[0, 0, 0]] * 32}),
        ]:
            with self.subTest(name=name), self.assertRaises(AgentResponseError):
                registry.start(name, args, context())
        self.client.request.assert_not_called()

    def test_cube_tool_check_runs_entire_service_chain_without_emitting_motion(self):
        self.respond("/v1/sam3/batch", {"results": [
            self.sam_response() | {"index": index, "image_index": 0, "text_index": index, "text": text}
            for index, text in enumerate(["red cube", "green cube"])
        ]})
        self.respond("/v1/grasps", {"frame_id": "world", "grasps": [
            {"pose": translated(0, 0, 1), "confidence": 0.9},
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [trajectory_response(index=0)]})
        agents = ToolCheckAgents("front")
        controller = VLMController(context(), planner=agents, actor=agents, tools=self.tools.registry,
                                   initial_logical_actions={"arm/gripper": -1.0})
        controller.control(obs())
        self.assertTrue(controller.done)
        self.assertEqual(controller.state.steps, 0)
        self.assertEqual([path for path, body in self.requests], ["/v1/sam3/batch", "/v1/grasps", "/v1/trajectory/batch"])
        self.assertFalse(controller.state.tool_history[-1]["output"]["trajectories"][0]["executed"])
        self.assertEqual(len(controller._tool_images), 2)

    def test_sam3_encodes_current_rgb_and_keeps_masks_out_of_actor_history(self):
        self.respond("/v1/sam3", self.sam_response())
        result = self.execution("sam3", {"camera": "front", "text": "cup"}).advance(obs()).result
        payload = self.requests[0][1]
        with Image.open(BytesIO(base64.b64decode(payload["image"]))) as image:
            np.testing.assert_array_equal(np.array(image), obs()["camera_rgb"]["front"])
        self.assertEqual(payload["text"], "cup")
        self.assertEqual(result.status, "success")
        item = result.output["objects"][0]
        self.assertNotIn("mask", item)
        self.assertEqual(self.tools.artifacts.get(item["mask_ref"], "mask")["mask"].shape, (8, 8))
        cloud = self.tools.artifacts.get(item["points_ref"], "points")
        self.assertEqual(len(cloud["points"]), 64)
        np.testing.assert_allclose(cloud["points"][0], [-0.04, -0.04, 1])
        self.assertEqual(cloud["world_from_object"], translated(0, 0, 2))
        self.assertLess(len(json.dumps(result.output)), 1000)
        self.assertEqual(len(result.images), 1)
        self.assertIn('SAM3 "cup"', result.images[0].caption)
        self.assertFalse(np.array_equal(result.images[0].pixels, obs()["camera_rgb"]["front"]))
        self.assertFalse(result.images[0].pixels.flags.writeable)

    def test_sam3_batch_returns_separate_refs_previews_and_clouds(self):
        self.respond("/v1/sam3/batch", {"results": [
            self.sam_response() | {"index": index, "text": text}
            for index, text in enumerate(["red cube", "green cube"])
        ]})
        result = self.execution("sam3", {"camera": "front", "texts": [" red cube ", "green cube"]}).advance(obs()).result
        self.assertEqual(len(self.requests), 1)
        body = self.requests[0][1]
        self.assertEqual(body["texts"], ["red cube", "green cube"])
        with Image.open(BytesIO(base64.b64decode(body["image"]))) as image:
            np.testing.assert_array_equal(np.array(image), obs()["camera_rgb"]["front"])
        rows = result.output["results"]
        self.assertEqual([r["text"] for r in rows], ["red cube", "green cube"])
        self.assertEqual([r["index"] for r in rows], [0, 1])
        self.assertEqual(len(result.images), 2)
        self.assertEqual([c["label"] for c in result.scene["clouds"]], ["red cube #0", "green cube #0"])
        refs = [r["objects"][0]["points_ref"] for r in rows]
        self.assertNotEqual(*refs)
        for reference in refs:
            self.assertEqual(len(self.tools.artifacts.get(reference, "points")["points"]), 64)
        self.assertNotIn('"mask":', json.dumps(result.output))

    def test_sam3_batch_empty_prompt_and_missing_depth_are_normal(self):
        self.respond("/v1/sam3/batch", {"results": [
            self.sam_response() | {"index": 0, "text": "cup", "objects": []},
            self.sam_response() | {"index": 1, "text": "table"},
        ]})
        observation = obs()
        del observation["camera_depth"]
        result = self.execution("sam3", {"camera": "front", "texts": ["cup", "table"]}).advance(observation).result
        self.assertEqual(result.status, "success")
        self.assertEqual(result.output["results"][0]["objects"], [])
        self.assertIn("points_unavailable", result.output["results"][1]["objects"][0])
        self.assertEqual(result.scene["clouds"], [])

    def test_sam3_batch_rejects_malformed_order_and_masks(self):
        for rows in ([], [self.sam_response() | {"index": 1, "text": "cup"}],
                     [self.sam_response() | {"index": 0, "text": "table"}],
                     [self.sam_response() | {"index": 0, "text": "cup", "height": 99}],
                     [self.sam_response() | {"index": 0, "text": "cup", "objects": [{"mask": "bad"}]}]):
            with self.subTest(rows=rows):
                self.respond("/v1/sam3/batch", {"results": rows})
                with self.assertRaises(ToolError):
                    self.execution("sam3", {"camera": "front", "texts": ["cup"]}).advance(obs())

    def test_sam3_batch_capacity_and_argument_validation(self):
        for args in ({"texts": []}, {"texts": ["cup"] * 5}, {"text": "cup", "texts": ["cup"]}):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("sam3", {"camera": "front", **args})
        with self.assertRaises(AgentResponseError):
            self.execution("sam3", {"camera": "front", "texts": ["cup", " "]}).advance(obs())
        self.tools = ManipulationTools(self.config, client=self.client, artifacts=ArtifactStore(max_entries=3))
        with self.assertRaisesRegex(ToolError, "max_objects"):
            self.execution("sam3", {"camera": "front", "texts": ["cup", "table"], "max_objects": 1}).advance(obs())
        self.client.request.assert_not_called()

    def test_sam3_without_depth_still_returns_segmentation(self):
        self.respond("/v1/sam3", self.sam_response())
        observation = obs()
        del observation["camera_depth"]
        result = self.execution("sam3", {"camera": "front", "text": "cup"}).advance(observation).result
        for cloud, detected in zip(result.scene["clouds"], result.output["objects"]):
            np.testing.assert_allclose(np.mean(cloud["points"], axis=0), detected["geometry"]["visible_centroid"])
        self.assertNotIn("clouds", result.output)
        item = result.output["objects"][0]
        self.assertEqual(result.status, "success")
        self.assertNotIn("points_ref", item)
        self.assertIn("camera_depth", item["points_unavailable"])

    def test_reference_placement_preserves_grasp_offset_and_uses_world_clouds(self):
        # Two observed boxes in a translated camera frame. Placement must align
        # centers horizontally and the source bottom with the support top.
        corners = np.array([[x, y, z] for x in [-0.025, 0.025]
                            for y in [-0.025, 0.025] for z in [0, 0.05]])
        source = self.tools.artifacts.store_points(np.tile(corners, (4, 1)),
            frame_id="camera", world_from_object=translated(1, 2, 3))
        support = self.tools.artifacts.store_points(np.tile(corners, (4, 1)),
            frame_id="camera", world_from_object=translated(1.2, 2.3, 3))
        self.respond("/v1/grasps", {"frame_id": "camera", "grasps": [
            {"pose": translated(0.01, 0.02, 0.13), "confidence": 0.9},
        ]})
        grasp = self.execution("grasp", {"points_ref": source, "scene_points_ref": support}).advance(obs()).result.output
        args = {"grasp_ref": grasp["grasp_ref"], "grasp_index": 0}
        approach = self.execution("move_to", {**args, "pregrasp_distance": 0.08})
        np.testing.assert_allclose(approach.final_pose["position"], [1.01, 2.02, 2.95])
        transport = self.execution("move_to", {
            **args, "support_points_ref": support, "offset_world": [0, 0, 0.12],
        })
        np.testing.assert_allclose(transport.final_pose["position"], [1.21, 2.32, 3.203])
        self.assertEqual(transport.final_pose["quaternion_wxyz"], [1, 0, 0, 0])
        turned = self.execution("move_to", {
            **args, "support_points_ref": support, "placement_yaw": np.pi / 2,
            "offset_world": [.1, 0, .12],
        })
        # Rotate about the source object center, then translate to the support.
        # Explicit world offsets remain in world axes after the turn.
        np.testing.assert_allclose(turned.final_pose["position"], [1.28, 2.31, 3.203])
        np.testing.assert_allclose(turned.final_pose["quaternion_wxyz"], [2**-.5, 0, 0, 2**-.5])
        with self.assertRaises(AgentResponseError):
            self.execution("move_to", {**args, "placement_yaw": np.pi / 2})
        # Offsets must not mutate the stored grasp used by later descent/lift calls.
        np.testing.assert_allclose(self.tools.grasp_targets(grasp["grasp_ref"])[0]["position"],
                                   [1.01, 2.02, 3.03])

    def test_sam3_uses_calibration_from_same_observation_for_moving_camera(self):
        self.respond("/v1/sam3", self.sam_response())
        observation = obs()
        calibration = deepcopy(self.config.camera_calibrations["front"])
        calibration["world_from_camera"] = translated(4, 5, 6)
        observation["camera_calibration"] = {"front": calibration}
        result = self.execution("sam3", {"camera": "front", "text": "cup"}).advance(observation).result
        for cloud, detected in zip(result.scene["clouds"], result.output["objects"]):
            np.testing.assert_allclose(np.mean(cloud["points"], axis=0), detected["geometry"]["visible_centroid"])
        self.assertNotIn("clouds", result.output)
        cloud = self.tools.artifacts.get(result.output["objects"][0]["points_ref"], "points")
        self.assertEqual(cloud["world_from_object"], translated(4, 5, 6))

    def test_projection_filters_invalid_and_far_plane_depth(self):
        depth = np.ones((8, 8))
        depth[0] = np.nan
        depth[1] = 10
        depth[2] = 0
        points, _ = masked_points(depth, np.ones((8, 8), dtype=bool), self.config.camera_calibrations["front"])
        self.assertEqual(len(points), 40)
        depth[3:5] = -1
        with self.assertRaisesRegex(ToolError, "32"):
            masked_points(depth, np.ones((8, 8), dtype=bool), self.config.camera_calibrations["front"])

    def test_sam_to_grasp_to_move_to_uses_refs_frames_and_measured_joints(self):
        self.respond("/v1/sam3", self.sam_response())
        self.respond("/v1/grasps", {"frame_id": "front", "grasps": [
            {"pose": translated(0, 0, 1), "confidence": 0.9, "collision_status": "unchecked"},
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [trajectory_response(index=0)]})
        segmentation = self.execution("sam3", {"camera": "front", "text": "cup"}).advance(obs()).result
        points_ref = segmentation.output["objects"][0]["points_ref"]
        grasp = self.execution("grasp", {"points_ref": points_ref,
            "scene_points_ref": segmentation.output["objects"][0]["scene_points_ref"], "top_k": 1}).advance(obs()).result
        self.assertEqual(grasp.images[0].pixels.shape, (390, 960, 3))
        self.assertIn("front / XY, XZ, YZ", grasp.images[0].caption)
        self.assertEqual(self.requests[1][1]["frame_id"], "front")
        self.assertEqual(self.requests[1][1]["gripper_id"], "gloria_m")
        target = grasp.output["grasps"][0]["world_tool_pose"]
        np.testing.assert_allclose(target["position"], [0, 0, 2.9])
        result = self.execution("move_to", {"grasp_ref": grasp.output["grasp_ref"], "indices": [0], "execute": False}).advance(obs(0.3)).result
        self.assertEqual(result.status, "success")
        request = self.requests[2][1]
        self.assertEqual(request["current_joints"], {"shoulder": 0.3})
        self.assertEqual(request["final_poses"], [target])
        self.assertEqual(request["world_from_base"], self.config.world_from_base)
        self.assertEqual(request["session_id"], "session")

    def test_nonidentity_grasp_mount_and_object_rotations(self):
        quarter_turn = {"position": [1, 2, 3], "quaternion_wxyz": [np.sqrt(0.5), 0, 0, np.sqrt(0.5)]}
        transformed = compose(compose(quarter_turn, translated(1, 0, 0)), inverse(translated(0.1, 0, 0)))
        np.testing.assert_allclose(transformed["position"], [1, 2.9, 3])
        np.testing.assert_allclose(compose(quarter_turn, inverse(quarter_turn))["position"], [0, 0, 0], atol=1e-14)

    def test_raw_point_cloud_requires_frame_and_applies_transform(self):
        scene = self.tools.artifacts.store_points([[2, 0, 0]] * 32,
            frame_id="world", world_from_object=IDENTITY)
        self.respond("/v1/grasps", {"frame_id": "object", "grasps": [{"pose": IDENTITY, "confidence": 1.0}]})
        result = self.execution("grasp", {
            "scene_points_ref": scene, "points": [[0, 0, 0]] * 32, "frame_id": "object", "world_from_object": translated(1, 0, 0),
        }).advance(obs()).result
        np.testing.assert_allclose(result.output["grasps"][0]["world_tool_pose"]["position"], [1, 0, -0.1])

    def test_no_grasp_is_an_error_result(self):
        scene = self.tools.artifacts.store_points([[2, 0, 0]] * 32,
            frame_id="world", world_from_object=IDENTITY)
        self.respond("/v1/grasps", {"frame_id": "object", "grasps": []})
        result = self.execution("grasp", {
            "scene_points_ref": scene, "points": [[0, 0, 0]] * 32, "frame_id": "object", "world_from_object": IDENTITY,
        }).advance(obs()).result
        self.assertEqual(result.status, "error")

    def test_trajectory_plans_from_first_observation_and_replans_truncated_chunks(self):
        self.respond("/v1/trajectory", trajectory_response(truncated=True), trajectory_response((0.3,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        self.client.request.assert_not_called()
        self.assertEqual(execution.advance(obs()).joint_targets, {"arm/shoulder": 0.1})
        self.assertEqual(execution.advance(obs(0.09)).joint_targets, {"arm/shoulder": 0.2})
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(execution.advance(obs(0.19)).joint_targets, {"arm/shoulder": 0.3})
        self.assertEqual(self.requests[1][1]["current_joints"], {"shoulder": 0.19})
        self.assertEqual(self.requests[1][1]["control_frequency"], 10)
        result = execution.advance(obs(0.3)).result
        self.assertEqual(result.status, "success")
        self.assertTrue(result.output["endpoint_reached"])
        self.assertEqual(result.output["chunks_planned"], 2)
        self.assertEqual(result.output["action_steps"], 3)

    def test_trajectory_plan_only_and_grasp_target_selection(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [{"world_tool_pose": translated(0, 0, 1)}]})
        self.respond("/v1/trajectory", trajectory_response())
        result = self.execution("move_to", {
            "grasp_ref": reference, "grasp_index": 0, "execute": False,
        }).advance(obs()).result
        self.assertFalse(result.output["executed"])
        self.assertEqual(result.output["action_steps"], 0)
        self.assertEqual(self.requests[0][1]["final_pose"], translated(0, 0, 1))
        artifact = self.tools.artifacts.get(result.output["trajectory_ref"], "trajectory")
        self.assertEqual(len(artifact["action_chunk"]), 2)

    def test_trajectory_batch_preserves_selection_and_mixed_failures(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [
            {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [
            trajectory_response(index=0), trajectory_response((), index=1, success=False),
        ]})
        tick = self.execution("move_to", {
            "grasp_ref": reference, "indices": [2, 0], "execute": False,
        }).advance(obs())
        self.assertIsNone(tick.joint_targets)
        self.assertEqual(tick.result.status, "success")
        self.assertEqual(tick.result.output["grasp_indices"], [2, 0])
        self.assertEqual(tick.result.output["trajectories"][0]["measured_joints"], {"shoulder": 0.0})
        self.assertEqual([r["success"] for r in tick.result.output["trajectories"]], [True, False])
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(self.requests[0][1]["final_poses"], [translated(2, 0, 0), translated(0, 0, 0)])
        self.assertEqual(self.requests[0][1]["current_joints"], {"shoulder": 0.0})

    def test_pregrasp_checks_continuation_to_original_grasp(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [{
            "world_tool_pose": translated(0, 0, 1), "approach_direction_world": [0, 0, -1],
        }]})
        self.respond("/v1/trajectory", trajectory_response())
        result = self.execution("move_to", {
            "grasp_ref": reference, "grasp_index": 0, "pregrasp_distance": 0.08,
            "offset_world": [0.1, 0, 0], "execute": False,
        }).advance(obs()).result
        self.assertEqual(result.status, "success")
        request = self.requests[0][1]
        self.assertEqual(request["final_pose"], translated(0.1, 0, 1.08))
        self.assertEqual(request["approach_pose"], translated(0.1, 0, 1))
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertEqual(result.output["target_kind"], "pregrasp")
        self.assertEqual(result.output["contact_pose"], request["approach_pose"])
        continuation = result.output["contact_approach_args"]
        self.assertNotIn("execute", continuation)
        contact = self.execution("move_to", continuation)
        self.assertEqual(contact.final_pose, request["approach_pose"])
        self.assertTrue(contact.args["cartesian"])

    def test_reached_pregrasp_still_requires_contact_before_closure(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [{
            "world_tool_pose": translated(0, 0, 1), "approach_direction_world": [0, 0, -1],
        }]})
        self.respond("/v1/trajectory", trajectory_response((.1,)))
        execution = self.execution("move_to", {
            "grasp_ref": reference, "grasp_index": 0, "pregrasp_distance": .04,
        })
        execution.advance(obs())
        measured = obs(.1) | {"manipulation_obs": {"world_tool_pose": translated(0, 0, 1.04)}}
        result = execution.advance(measured).result
        self.assertEqual(result.status, "success")
        self.assertTrue(result.output["endpoint_reached"])
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertAlmostEqual(result.output["measured_distance_to_contact_m"], .04)
        self.assertEqual(result.output["action_steps"], 1)
        self.assertEqual(len(self.requests), 1)

    def test_failed_pregrasp_reports_measured_contact_gap(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [{
            "world_tool_pose": translated(0, 0, 1), "approach_direction_world": [0, 0, -1],
        }]})
        self.respond("/v1/trajectory", trajectory_response((.1,)))
        execution = self.execution("move_to", {
            "grasp_ref": reference, "grasp_index": 0, "pregrasp_distance": .04, "max_steps": 1,
        })
        execution.advance(obs())
        measured = obs(.05) | {"manipulation_obs": {"world_tool_pose": translated(0, 0, 1.08)}}
        result = execution.advance(measured).result
        self.assertEqual(result.status, "error")
        self.assertFalse(result.output["endpoint_reached"])
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertAlmostEqual(result.output["measured_distance_to_contact_m"], .08)

    def test_trajectory_batch_rejects_execution_and_ambiguous_targets(self):
        for args in (
            {"targets": [IDENTITY]}, {"targets": [IDENTITY], "execute": True},
            {"targets": [], "execute": False},
            {"targets": [IDENTITY], "final_pose": IDENTITY, "execute": False},
            {"grasp_ref": "g", "indices": [0, 0], "execute": False},
        ):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("move_to", args)
        self.client.request.assert_not_called()

    def test_pregrasp_batch_preserves_approach_order(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [
            {"world_tool_pose": translated(index, 0, 0), "approach_direction_world": [0, 0, -1]}
            for index in range(3)
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [
            trajectory_response(index=0), trajectory_response(index=1),
        ]})
        result = self.execution("move_to", {
            "grasp_ref": reference, "indices": [2, 0], "pregrasp_distance": 0.08, "execute": False,
        }).advance(obs()).result
        request = self.requests[0][1]
        self.assertEqual(request["final_poses"], [translated(2, 0, .08), translated(0, 0, .08)])
        self.assertEqual(request["approach_poses"], [translated(2, 0, 0), translated(0, 0, 0)])
        for row, selected in zip(result.output["trajectories"], [2, 0]):
            self.assertEqual(row["target_kind"], "pregrasp")
            self.assertFalse(row["contact_approach_executed"])
            self.assertEqual(row["contact_approach_args"]["grasp_index"], selected)
            self.assertEqual(row["contact_pose"], translated(selected, 0, 0))

    def test_trajectory_failure_reports_service_reason_before_moving(self):
        self.respond("/v1/trajectory", trajectory_response((), success=False,
            failure_reason="Try a shorter pregrasp distance"))
        with self.assertRaisesRegex(ToolError, "No valid trajectory.*shorter pregrasp"):
            self.execution("move_to", {"final_pose": IDENTITY}).advance(obs())

    def test_continuation_batch_uses_original_grasp_and_selected_order(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [
            {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [
            trajectory_response(index=0), trajectory_response(index=1),
        ]})
        self.execution("move_to", {
            "grasp_ref": reference, "indices": [2, 0], "offset_world": [0, 0, .04],
            "continuation": [{}, {"offset_world": [0, 0, .03]}], "execute": False,
        }).advance(obs())
        request = self.requests[0][1]
        self.assertEqual(request["continuation_pose_sequences"], [
            [translated(2, 0, 0), translated(2, 0, .03)],
            [translated(0, 0, 0), translated(0, 0, .03)],
        ])

    def test_single_execution_sends_the_same_continuation(self):
        self.respond("/v1/trajectory", trajectory_response())
        self.execution("move_to", {"final_pose": IDENTITY,
            "continuation": [{"offset_world": [0, 0, .05]}]}).advance(obs())
        self.assertEqual(self.requests[0][1]["continuation_poses"], [translated(0, 0, .05)])

    def test_trajectory_batch_validates_rows_and_path_limits(self):
        for rows in ([], [trajectory_response(index=1)],
                     [trajectory_response(index=0, success="yes")],
                     [trajectory_response((3.0,), index=0)]):
            with self.subTest(rows=rows):
                self.respond("/v1/trajectory/batch", {"trajectories": rows})
                with self.assertRaises(ToolError):
                    self.execution("move_to", {"targets": [IDENTITY], "execute": False}).advance(obs())
        self.respond("/v1/trajectory/batch", {"trajectories": [trajectory_response((), index=0, success=False)]})
        result = self.execution("move_to", {"targets": [IDENTITY], "execute": False}).advance(obs()).result
        self.assertEqual(result.status, "error")

    def test_trajectory_settling_is_bounded_and_does_not_claim_success(self):
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        for _ in range(3):
            self.assertIsNotNone(execution.advance(obs()).joint_targets)
        result = execution.advance(obs()).result
        self.assertEqual(result.status, "error")
        self.assertFalse(result.output["endpoint_reached"])

    def test_measured_tool_pose_and_joints_must_both_reach_target(self):
        self.tools.config = replace(self.config, tool_position_tolerance=0.003)
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        measured = obs(0.1)
        measured['manipulation_obs'] = {'world_tool_pose': translated(0.02, 0, 0)}
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured = obs(0.08)
        measured['manipulation_obs'] = {'world_tool_pose': translated(0.001, 0, 0)}
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured = obs(0.1)
        measured['manipulation_obs'] = {'world_tool_pose': translated(0.001, 0, 0)}
        result = execution.advance(measured).result
        self.assertEqual(result.status, 'success')
        self.assertAlmostEqual(result.output['pose_errors']['position_m'], 0.001)

    def test_stationary_tool_pose_can_complete_with_nullspace_joint_error(self):
        self.tools.config = replace(self.config, tool_position_tolerance=0.003)
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        measured = obs(.08)
        measured["manipulation_obs"] = {"world_tool_pose": translated(.001, 0, 0)}
        measured["joint_velocity"] = np.array([0, .2])
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured["joint_velocity"] = np.zeros(2)
        result = execution.advance(measured).result
        self.assertEqual(result.status, "success")
        self.assertGreater(result.output["joint_errors"]["shoulder"], self.config.joint_tolerance)

    def test_bad_trajectories_are_rejected_before_any_action(self):
        for response in [
            trajectory_response((), success=False), trajectory_response(()),
            trajectory_response((0.1, 3.0)), trajectory_response((0.1, 0.9)),
            trajectory_response(control_frequency=20),
            trajectory_response(action_chunk=[{"unexpected": 0.1}]),
        ]:
            with self.subTest(response=response):
                self.respond("/v1/trajectory", response)
                with self.assertRaises(ToolError):
                    self.execution("move_to", {"final_pose": IDENTITY}).advance(obs())

    def test_registry_service_error_enters_controller_history(self):
        self.respond("/v1/trajectory", ManipulationError("deadline_exceeded", "Service timed out", True))
        actor = FakeActor({"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}}, finish())
        controller = VLMController(
            context(), planner=FakePlanner(plan("check")), actor=actor, tools=self.tools.registry,
            initial_logical_actions={"arm/gripper": 1},
        )
        controller.control(obs())
        history = actor.contexts[-1].tool_history[0]
        self.assertEqual(history["status"], "error")
        self.assertIn("deadline_exceeded", history["error"])
        self.assertIn("retryable=True", history["error"])

    def test_controller_normalizes_motion_and_preserves_other_robot_and_last_gripper_command(self):
        close_action = {"arm": np.array([1.0, 0.0]), "other_robot": np.array([0.5])}
        self.tools.registry.register(ToolDefinition(
            "close", "Test gripper command", {"type": "object"},
            lambda args, context: ActionSequence([close_action], lambda obs: ToolResult("success")),
        ))
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        actor = FakeActor(
            {"action": "tool", "tool": "close", "args": {}},
            {"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}}, finish(),
        )
        controller = VLMController(
            context(), planner=FakePlanner(plan("move")), actor=actor, tools=self.tools.registry,
            initial_logical_actions={"arm/gripper": -1},
        )
        controller.control(obs())
        controller.on_step(obs())
        action = controller.control(obs())
        np.testing.assert_allclose(action["arm"], [1.0, 0.05])
        np.testing.assert_allclose(action["other_robot"], [0.5])
        self.assertFalse(controller.done)
        controller.on_step(obs(0.1))
        controller.control(obs(0.1))
        self.assertTrue(controller.done)
        self.assertTrue(actor.contexts[-1].tool_history[-1]["output"]["endpoint_reached"])

    def test_budget_stops_truncated_trajectory_without_another_service_request(self):
        self.respond("/v1/trajectory", trajectory_response((0.1,), True))
        metadata = context()
        metadata["max_steps"] = 1
        controller = VLMController(
            metadata, planner=FakePlanner(plan("move")),
            actor=FakeActor({"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}}),
            tools=self.tools.registry, initial_logical_actions={"arm/gripper": 1},
        )
        controller.control(obs())
        controller.on_step(obs(0.1))
        controller.control(obs(0.1))
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")

    def test_missing_or_stale_artifacts_and_missing_joints_fail_explicitly(self):
        with self.assertRaisesRegex(ToolError, "expired"):
            self.execution("grasp", {"points_ref": "missing", "scene_points_ref": "missing"}).advance(obs())
        with self.assertRaisesRegex(ToolError, "measured joints"):
            self.execution("move_to", {"final_pose": IDENTITY}).advance({"joint_position": []})
        self.client.request.assert_not_called()
        store = ArtifactStore(max_entries=1)
        reference = store.put("mask", np.zeros((2, 2)))
        store.put("mask", np.ones((2, 2)))
        with self.assertRaises(ToolError):
            store.get(reference, "mask")

    def test_move_to_preserves_selected_grasp_indices_and_dynamic_base_pose(self):
        reference = self.tools.artifacts.put("grasps", {"grasps": [
            {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
        ]})
        self.respond("/v1/trajectory/batch", {"trajectories": [
            trajectory_response(index=0),
            trajectory_response((), index=1, success=False),
        ]})
        observation = obs()
        observation["manipulation_obs"] = {"world_from_base": translated(3, 4, 5)}
        result = self.execution("move_to", {"grasp_ref": reference, "indices": [2, 0], "execute": False}).advance(observation).result
        self.assertEqual(result.output["grasp_indices"], [2, 0])
        self.assertEqual(self.requests[0][1]["final_poses"], [translated(2, 0, 0), translated(0, 0, 0)])
        self.assertEqual(self.requests[0][1]["world_from_base"], translated(3, 4, 5))

    def test_sam3_rejects_malformed_masks_and_insufficient_artifact_capacity(self):
        response = self.sam_response()
        response["objects"][0]["mask"] = "not base64"
        self.respond("/v1/sam3", response)
        with self.assertRaisesRegex(ToolError, "Malformed SAM3"):
            self.execution("sam3", {"camera": "front", "text": "cup"}).advance(obs())
        self.tools = ManipulationTools(self.config, client=self.client, artifacts=ArtifactStore(max_entries=1))
        with self.assertRaisesRegex(ToolError, "max_objects"):
            self.execution("sam3", {"camera": "front", "text": "cup", "max_objects": 1}).advance(obs())
        self.assertEqual(len(self.requests), 1)

    def test_truncated_trajectory_obeys_max_chunks(self):
        from dataclasses import replace

        self.tools = ManipulationTools(replace(self.config, max_chunks=1), client=self.client)
        self.respond("/v1/trajectory", trajectory_response((0.1,), True))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        with self.assertRaisesRegex(ToolError, "max_chunks"):
            execution.advance(obs(0.1))
        self.assertEqual(len(self.requests), 1)

    def test_actor_can_chain_all_three_tools_using_history_artifact_references(self):
        self.respond("/v1/sam3/batch", {"results": [self.sam_response() | {"index": 0, "image_index": 0, "text_index": 0, "text": "cup"}]})
        self.respond("/v1/grasps", {"frame_id": "world", "grasps": [
            {"pose": IDENTITY, "confidence": 0.9, "collision_status": "unchecked"},
        ]})
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))

        class ChainingActor:
            def decide(self, context):
                history = context.tool_history
                if not history:
                    return {"action": "tool", "tool": "perceive", "args": {"cameras": ["front"], "texts": ["cup"]}}
                if history[-1]["tool"] == "perceive":
                    reference = history[-1]["output"]["results"][0]["objects"][0]["points_ref"]
                    scene = history[-1]["output"]["results"][0]["objects"][0]["scene_points_ref"]
                    return {"action": "tool", "tool": "grasp", "args": {
                        "points_ref": reference, "scene_points_ref": scene}}
                if history[-1]["tool"] == "grasp":
                    return {"action": "tool", "tool": "move_to", "args": {
                        "grasp_ref": history[-1]["output"]["grasp_ref"], "grasp_index": 0,
                    }}
                return finish()

        controller = VLMController(
            context(), planner=FakePlanner(plan("approach")), actor=ChainingActor(),
            tools=self.tools.registry, initial_logical_actions={"arm/gripper": -1},
        )
        action = controller.control(obs())
        np.testing.assert_allclose(action["arm"], [-1, 0.05])
        self.assertEqual([path for path, _ in self.requests], ["/v1/sam3/batch", "/v1/grasps", "/v1/trajectory"])
        controller.on_step(obs(0.1))
        controller.control(obs(0.1))
        self.assertTrue(controller.done)
        self.assertEqual([item["status"] for item in controller.state.tool_history], ["success"] * 3)


if __name__ == "__main__":
    unittest.main()
