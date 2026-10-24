"""Public tool contracts and controller integration with fake services."""

import unittest

import numpy as np
from manipulation_tools.client import ManipulationError

from controller.agents.models import AgentResponseError
from controller.tools import ActionSequence, ToolDefinition, ToolError, ToolResult
from controller.tools.manipulation import ArtifactStore, create_manipulation_registry
from controller.vlm import VLMController
from tests.support.agents import FakeActor, FakePlanner, finish, plan
from tests.support.manipulation import (
    IDENTITY,
    ManipulationTestCase,
    context,
    obs,
    trajectory_response,
)


class ManipulationRegistryTests(ManipulationTestCase):
    def test_registry_exposes_only_perceive_for_perception_and_rejects_unsafe_state_overrides(
        self,
    ):
        registry = create_manipulation_registry(self.config, client=self.client)
        self.assertEqual(
            {item["name"] for item in registry.descriptions()},
            {"grasp", "move_to", "perceive", "python"},
        )
        for removed in ("sam3", "multiview", "fuse_detections", "ik", "trajectory"):
            with (
                self.subTest(removed=removed),
                self.assertRaisesRegex(AgentResponseError, "Unknown tool"),
            ):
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

    def test_registry_service_error_enters_controller_history(self):
        self.respond(
            "/v1/trajectory",
            ManipulationError("deadline_exceeded", "Service timed out", True),
        )
        actor = FakeActor(
            {"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}},
            finish(),
        )
        controller = VLMController(
            context(),
            planner=FakePlanner(plan("check")),
            actor=actor,
            tools=self.tools.registry,
            initial_logical_actions={"arm/gripper": 1},
        )
        controller.control(obs())
        history = actor.contexts[-1].tool_history[0]
        self.assertEqual(history["status"], "error")
        self.assertIn("deadline_exceeded", history["error"])
        self.assertIn("retryable=True", history["error"])

    def test_controller_normalizes_motion_and_preserves_other_robot_and_last_gripper_command(
        self,
    ):
        close_action = {"arm": np.array([1.0, 0.0]), "other_robot": np.array([0.5])}
        self.tools.registry.register(
            ToolDefinition(
                "close",
                "Test gripper command",
                {"type": "object"},
                lambda args, context: ActionSequence(
                    [close_action], lambda obs: ToolResult("success")
                ),
            )
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        actor = FakeActor(
            {"action": "tool", "tool": "close", "args": {}},
            {"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}},
            finish(),
        )
        controller = VLMController(
            context(),
            planner=FakePlanner(plan("move")),
            actor=actor,
            tools=self.tools.registry,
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
        self.assertTrue(
            actor.contexts[-1].tool_history[-1]["output"]["endpoint_reached"]
        )

    def test_budget_stops_truncated_trajectory_without_another_service_request(self):
        self.respond("/v1/trajectory", trajectory_response((0.1,), True))
        metadata = context()
        metadata["max_steps"] = 1
        controller = VLMController(
            metadata,
            planner=FakePlanner(plan("move")),
            actor=FakeActor(
                {"action": "tool", "tool": "move_to", "args": {"final_pose": IDENTITY}}
            ),
            tools=self.tools.registry,
            initial_logical_actions={"arm/gripper": 1},
        )
        controller.control(obs())
        controller.on_step(obs(0.1))
        controller.control(obs(0.1))
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")

    def test_missing_or_stale_artifacts_and_missing_joints_fail_explicitly(self):
        with self.assertRaisesRegex(ToolError, "expired"):
            self.execution(
                "grasp", {"points_ref": "missing", "scene_points_ref": "missing"}
            ).advance(obs())
        with self.assertRaisesRegex(ToolError, "measured joints"):
            self.execution("move_to", {"final_pose": IDENTITY}).advance(
                {"joint_position": []}
            )
        self.client.request.assert_not_called()
        store = ArtifactStore(max_entries=1)
        reference = store.put("mask", np.zeros((2, 2)))
        store.put("mask", np.ones((2, 2)))
        with self.assertRaises(ToolError):
            store.get(reference, "mask")

    def test_actor_can_chain_all_three_tools_using_history_artifact_references(self):
        self.respond(
            "/v1/sam3/batch",
            {
                "results": [
                    self.sam_response()
                    | {"index": 0, "image_index": 0, "text_index": 0, "text": "cup"}
                ]
            },
        )
        self.respond(
            "/v1/grasps",
            {
                "frame_id": "world",
                "grasps": [
                    {
                        "pose": IDENTITY,
                        "confidence": 0.9,
                        "collision_status": "unchecked",
                    },
                ],
            },
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))

        class ChainingActor:
            def decide(self, context):
                history = context.tool_history
                if not history:
                    return {
                        "action": "tool",
                        "tool": "perceive",
                        "args": {"cameras": ["front"], "texts": ["cup"]},
                    }
                if history[-1]["tool"] == "perceive":
                    reference = history[-1]["output"]["results"][0]["objects"][0][
                        "points_ref"
                    ]
                    scene = history[-1]["output"]["results"][0]["objects"][0][
                        "scene_points_ref"
                    ]
                    return {
                        "action": "tool",
                        "tool": "grasp",
                        "args": {"points_ref": reference, "scene_points_ref": scene},
                    }
                if history[-1]["tool"] == "grasp":
                    return {
                        "action": "tool",
                        "tool": "move_to",
                        "args": {
                            "grasp_ref": history[-1]["output"]["grasp_ref"],
                            "grasp_index": 0,
                        },
                    }
                return finish()

        controller = VLMController(
            context(),
            planner=FakePlanner(plan("approach")),
            actor=ChainingActor(),
            tools=self.tools.registry,
            initial_logical_actions={"arm/gripper": -1},
        )
        action = controller.control(obs())
        np.testing.assert_allclose(action["arm"], [-1, 0.05])
        self.assertEqual(
            [path for path, _ in self.requests],
            ["/v1/sam3/batch", "/v1/grasps", "/v1/trajectory"],
        )
        controller.on_step(obs(0.1))
        controller.control(obs(0.1))
        self.assertTrue(controller.done)
        self.assertEqual(
            [item["status"] for item in controller.state.tool_history], ["success"] * 3
        )


if __name__ == "__main__":
    unittest.main()
