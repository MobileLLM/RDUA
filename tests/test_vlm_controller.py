"""Deterministic planner/actor lifecycle tests without models or simulation."""

import json
import unittest
from copy import deepcopy

import numpy as np

from utils.agents.models import AgentResponseError
from controller.agents.models import Plan, parse_decision
from controller.tools import (
    ActionSequence,
    PerceptionExecution,
    ToolDefinition,
    ToolError,
    ToolImage,
    ToolRegistry,
    ToolResult,
    ToolTick,
)
from controller.vlm import VLMController
from tests.support.agents import (
    FakeActor,
    FakePlanner,
    finish,
    metadata,
    observation,
    plan,
)


class VLMControllerTests(unittest.TestCase):
    def controller(self, planner, actor, tools=(), **kwargs):
        return VLMController(
            metadata(kwargs.pop("max_steps", 20)),
            planner=planner,
            actor=actor,
            tools=ToolRegistry(tools),
            initial_logical_actions={"gripper": -1.0},
            **kwargs,
        )

    def perception(self, operation=None):
        return ToolDefinition(
            "inspect",
            "Inspect current images",
            {"type": "object", "additionalProperties": False},
            lambda args, context: PerceptionExecution(
                operation or (lambda obs: ToolResult("success", {"found": True})),
            ),
        )

    def test_abort_is_failure_without_motion_or_false_completed_subgoal(self):
        events = []
        reason = "Remaining budget cannot cover contact, closure, lift and placement"
        decision = {"action": "abort", "reason": reason}
        self.assertEqual(parse_decision(decision).action, "abort")
        controller = VLMController(
            metadata(max_steps=4),
            planner=FakePlanner(plan("pick")),
            actor=FakeActor(decision),
            tools=ToolRegistry(),
            observer=events.append,
            initial_logical_actions={"gripper": -1.0},
        )
        controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(controller.state.status, "failed")
        self.assertEqual(controller.stop_reason, reason)
        self.assertEqual(controller.state.steps, 0)
        self.assertEqual(controller.state.episode_history[-1]["event"], "abort")
        self.assertNotIn("action", [event["event"] for event in events])
        controller.on_episode_end("controller_done", observation())
        self.assertEqual(controller.state.status, "failed")

    def test_scene_uses_measured_gripper_joints(self):
        controller = self.controller(FakePlanner(), FakeActor())
        scene = controller._robot_scene(
            observation()
            | {
                "viewer_joints": {"left_finger": 0.04, "right_finger": 0.04},
            }
        )
        self.assertEqual(
            scene["joints"], {"joint": 1.0, "left_finger": 0.04, "right_finger": 0.04}
        )

    def test_actor_receives_current_proprioception_without_inspection_tool(self):
        actor = FakeActor(finish())
        controller = self.controller(FakePlanner(plan("move")), actor)
        tool_pose = {"position": [1, 2, 3], "quaternion_wxyz": [1, 0, 0, 0]}
        fingers = {
            "gripper": {
                "joint_positions": {"left": 0.025, "right": -0.025},
                "joint_velocities": {"left": -0.08, "right": 0.08},
            }
        }
        controller.control(
            observation(position=0.4)
            | {
                "manipulation_obs": {
                    "world_tool_pose": tool_pose,
                    "gripper_state": fingers,
                },
                "camera_depth": {
                    "front": np.ones((3, 4)),
                    "uncalibrated": np.ones((3, 4)),
                },
                "camera_calibration": {"front": {}},
            }
        )
        state = actor.contexts[0].robot_state
        self.assertEqual(state["joint_positions"], {"joint": 0.4})
        self.assertEqual(state["world_tool_pose"], tool_pose)
        self.assertEqual(state["depth_cameras"], ["front"])
        self.assertEqual(state["gripper_commands"], {"gripper": -1})
        self.assertEqual(state["gripper_state"], fingers)
        fingers["gripper"]["joint_positions"]["left"] = 0
        self.assertEqual(
            state["gripper_state"]["gripper"]["joint_positions"]["left"], 0.025
        )

    def test_close_command_returns_measured_finger_motion_not_assumed_closure(self):
        from controller.tools.motion.joints import add_joint_tools

        registry = add_joint_tools(ToolRegistry(), metadata(), {"gripper": -1.0})
        execution = registry.start(
            "command_joints",
            {
                "joint_deltas": {},
                "grippers": {"gripper": 1.0},
                "steps": 1,
            },
            metadata(),
        )
        execution.advance(observation())
        fingers = {
            "gripper": {
                "joint_positions": {"left": 0.025, "right": -0.025},
                "joint_velocities": {"left": -0.08, "right": 0.08},
            }
        }
        result = execution.advance(
            observation()
            | {
                "manipulation_obs": {"gripper_state": fingers},
            }
        ).result
        self.assertEqual(result.output["gripper_commands"], {"gripper": 1.0})
        self.assertEqual(result.output["gripper_state"], fingers)

    def test_gripper_ramp_reaches_target_and_retains_it_across_commands(self):
        from controller.tools.motion.joints import add_joint_tools

        registry = add_joint_tools(ToolRegistry(), metadata(), {"gripper": -1.0})
        args = {
            "joint_deltas": {},
            "grippers": {"gripper": 1.0},
            "steps": 4,
            "ramp_steps": 3,
        }
        execution = registry.start("command_joints", args, metadata())
        commands = [
            float(execution.advance(observation()).action["robot"][1]) for _ in range(4)
        ]
        np.testing.assert_allclose(commands, [-1 / 3, 1 / 3, 1, 1])
        self.assertEqual(execution.advance(observation()).result.status, "success")
        following = registry.start(
            "command_joints", {**args, "grippers": {}, "ramp_steps": 1}, metadata()
        )
        self.assertEqual(following.advance(observation()).action["robot"][1], 1.0)
        with self.assertRaises(ToolError):
            registry.start("command_joints", {**args, "ramp_steps": 5}, metadata())

    def test_position_feedback_corrects_static_error_without_changing_gripper(self):
        motion = ToolDefinition(
            "move",
            "Hold a physical target",
            {"type": "object"},
            lambda args, context: ActionSequence(
                [{"robot": np.array([0.5, 1.0])}] * 50,
                lambda obs: ToolResult("success"),
            ),
        )
        controller = self.controller(
            FakePlanner(plan("move")),
            FakeActor({"action": "tool", "tool": "move", "args": {}}),
            [motion],
            max_steps=50,
            joint_feedback_gain=0.1,
        )
        current = observation(position=1.0)
        for _ in range(50):
            action = controller.control(current)
            self.assertEqual(action["robot"][1], 1.0)
            # A simple actuator with a static load error, independent of the
            # controller implementation. Feedback must remove the error.
            current = observation(position=float(action["robot"][0]) * 2 - 0.04)
            controller.on_step(current)
        self.assertLess(abs(current["joint_position"][0] - 1.0), 0.001)
        self.assertLessEqual(abs(controller._joint_bias["joint"]), 0.08)

    def test_initial_plan_multiple_tools_then_finish_all_subgoals(self):
        planner = FakePlanner(plan("grasp", "place"))
        actor = FakeActor(
            {"action": "tool", "tool": "inspect", "args": {}},
            {"action": "tool", "tool": "inspect", "args": {}},
            finish(),
            finish(),
        )
        controller = self.controller(planner, actor, [self.perception()])
        action = controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(controller.state.status, "completed")
        self.assertEqual(controller.state.subgoal_index, 2)
        self.assertEqual(controller.state.steps, 0)
        self.assertEqual(len(planner.contexts), 1)
        self.assertEqual(planner.contexts[0].instruction, metadata()["description"])
        self.assertEqual(len(actor.contexts[2].tool_history), 2)
        self.assertEqual(actor.contexts[2].tool_history[0]["output"], {"found": True})
        self.assertEqual(actor.contexts[3].tool_history, ())
        self.assertEqual(len(actor.contexts[3].previous_tool_history), 2)
        self.assertEqual(actor.contexts[3].subgoal.id, "place")
        np.testing.assert_array_equal(action["robot"], [0.5, -1.0])
        controller.control(observation())
        self.assertEqual(len(actor.contexts), 4)

    def test_tool_previews_are_bounded_and_scoped_to_subgoal(self):
        pixels = np.full((10, 12, 3), 70, dtype=np.uint8)
        preview = ToolImage("segmentation", pixels)
        pixels[:] = 0
        actor = FakeActor(
            *(
                [
                    {"action": "tool", "tool": "inspect", "args": {}},
                ]
                * 7
            ),
            finish(),
            finish(),
        )
        events = []
        controller = self.controller(
            FakePlanner(plan("pick", "place")),
            actor,
            [
                self.perception(
                    lambda obs: ToolResult(
                        "success", {"found": True}, images=(preview,)
                    )
                ),
            ],
            max_reasoning_steps=24,
            observer=events.append,
        )
        controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(len(actor.contexts[7].tool_images), 6)
        self.assertTrue(
            actor.contexts[7].tool_images[0].camera_id.startswith("Call 2 / inspect")
        )
        np.testing.assert_array_equal(actor.contexts[7].tool_images[0].pixels, 70)
        self.assertEqual(actor.contexts[8].tool_images, ())
        json.dumps(actor.contexts[7].tool_history, allow_nan=False)
        result_events = [event for event in events if event["event"] == "tool_result"]
        self.assertEqual(len(result_events), 7)
        self.assertEqual(result_events[0]["previews"][0].step, 0)

    def test_motion_waits_for_observation_and_preserves_start_images(self):
        assessed = []

        def assess(obs):
            assessed.append(obs["joint_position"][0])
            return ToolResult("success", {"reached": True})

        motion = ToolDefinition(
            "move",
            "Move robot",
            {"type": "object"},
            lambda args, context: ActionSequence(
                [{"robot": np.array([0.3, 1.0])}, {"robot": np.array([0.4, 1.0])}],
                assess,
            ),
        )
        actor = FakeActor(
            {"action": "tool", "tool": "move", "args": {}}, finish(), finish()
        )
        controller = self.controller(
            FakePlanner(plan("move", "verify")), actor, [motion]
        )
        initial = observation(10)
        np.testing.assert_allclose(controller.control(initial)["robot"], [0.3, 1.0])
        initial["camera_rgb"]["front"][:] = 99
        self.assertEqual(assessed, [])
        self.assertEqual(len(actor.contexts), 1)
        with self.assertRaisesRegex(RuntimeError, "on_step"):
            controller.control(observation(20))
        controller.on_step(observation(20))
        controller.control(observation(20))
        self.assertEqual(len(actor.contexts), 1)
        controller.on_step(observation(30, 0.8))
        hold = controller.control(observation(30, 0.8))
        self.assertEqual(assessed, [0.8])
        self.assertEqual(actor.contexts[1].start_images[0].pixels[0, 0, 0], 10)
        self.assertEqual(actor.contexts[1].current_images[0].pixels[0, 0, 0], 30)
        self.assertFalse(actor.contexts[1].start_images[0].pixels.flags.writeable)
        self.assertEqual(actor.contexts[2].start_images[0].step, 2)
        self.assertEqual(actor.contexts[1].tool_history[0]["end_step"], 2)
        np.testing.assert_allclose(hold["robot"], [0.4, 1.0])

    def test_replan_replaces_entire_plan_and_resets_history(self):
        planner = FakePlanner(plan("first", "obsolete"), plan("replacement"))
        actor = FakeActor(
            finish(),
            {"action": "tool", "tool": "inspect", "args": {}},
            {"action": "replan", "reason": "Object moved"},
            finish(),
        )
        controller = self.controller(planner, actor, [self.perception()])
        controller.control(observation(7))
        self.assertEqual(
            [item.id for item in controller.state.subgoals], ["replacement"]
        )
        self.assertEqual(controller.state.plan_revision, 2)
        self.assertEqual(planner.contexts[1].replan_reason, "Object moved")
        self.assertEqual(
            planner.contexts[1].completed_subgoals[0]["subgoal"]["id"], "first"
        )
        self.assertEqual(actor.contexts[-1].tool_history, ())
        self.assertEqual(controller.state.subgoal_index, 1)
        archives = [
            entry
            for entry in controller.state.episode_history
            if entry["event"] == "replan"
        ]
        self.assertEqual(len(archives[0]["tool_history"]), 1)

    def test_invalid_plans_and_decisions_feed_back_without_execution(self):
        planner = FakePlanner(plan(), plan("same", "same"), plan("valid"))
        actor = FakeActor(
            {"action": "finish", "reason": " "},
            {"action": "tool", "tool": "missing", "args": {}},
            {"action": "tool", "tool": "inspect", "args": {"unexpected": 1}},
            finish(),
        )
        controller = self.controller(planner, actor, [self.perception()])
        controller.control(observation())
        self.assertTrue(controller.done)
        self.assertIsNotNone(planner.contexts[1].feedback)
        self.assertIn("unique", planner.contexts[2].feedback)
        self.assertIn("Unknown tool", actor.contexts[2].feedback)
        self.assertIn("Invalid arguments", actor.contexts[3].feedback)
        self.assertEqual(controller.state.tool_history, [])

    def test_budget_interrupts_pending_motion_without_assessment(self):
        motion = ToolDefinition(
            "move",
            "Move robot",
            {"type": "object"},
            lambda args, context: ActionSequence(
                [{"robot": np.array([0.5, 1.0])}],
                lambda obs: self.fail("No tool/model work after budget exhaustion"),
            ),
        )
        actor = FakeActor({"action": "tool", "tool": "move", "args": {}})
        controller = self.controller(
            FakePlanner(plan("move")), actor, [motion], max_steps=1
        )
        controller.control(observation())
        controller.on_step(observation(1))
        self.assertTrue(controller.done)
        self.assertEqual(controller.state.status, "budget_exhausted")
        self.assertEqual(controller.state.tool_history[0]["status"], "interrupted")
        self.assertIsNone(controller.state.active_tool)
        controller.control(observation(1))
        self.assertEqual(len(actor.contexts), 1)

    def test_reasoning_limit_advances_environment_in_perception_loop(self):
        actor = FakeActor(*[{"action": "tool", "tool": "inspect", "args": {}}] * 10)
        controller = self.controller(
            FakePlanner(plan("inspect")),
            actor,
            [self.perception()],
            max_steps=1,
            max_reasoning_steps=5,
        )
        np.testing.assert_array_equal(
            controller.control(observation())["robot"], [0.5, -1.0]
        )
        self.assertEqual(controller.state.steps, 0)
        self.assertEqual(len(actor.contexts), 2)
        controller.on_step(observation())
        self.assertTrue(controller.done)

    def test_replan_loop_and_invalid_plan_loop_are_bounded(self):
        for responses, decisions in [
            ([plan("repeat")] * 4, [{"action": "replan", "reason": "Retry"}] * 4),
            ([plan()] * 4, []),
        ]:
            with self.subTest(responses=responses):
                planner = FakePlanner(*responses)
                controller = self.controller(
                    planner, FakeActor(*decisions), max_reasoning_steps=4
                )
                controller.control(observation())
                self.assertFalse(controller.done)
                self.assertLessEqual(len(planner.contexts), 4)

    def test_recoverable_tool_errors_reach_actor(self):
        def fail(obs):
            raise ToolError("Object was not found")

        actor = FakeActor({"action": "tool", "tool": "inspect", "args": {}}, finish())
        controller = self.controller(
            FakePlanner(plan("inspect")), actor, [self.perception(fail)]
        )
        controller.control(observation())
        self.assertEqual(actor.contexts[-1].tool_history[0]["status"], "error")
        self.assertIn("not found", actor.contexts[-1].tool_history[0]["error"])

    def test_factory_tool_error_is_recorded(self):
        def fail(args, context):
            raise ToolError("Service temporarily unavailable")

        actor = FakeActor({"action": "tool", "tool": "inspect", "args": {}}, finish())
        tool = ToolDefinition("inspect", "Inspect scene", {"type": "object"}, fail)
        controller = self.controller(FakePlanner(plan("inspect")), actor, [tool])
        controller.control(observation())
        self.assertEqual(actor.contexts[-1].tool_history[0]["status"], "error")

    def test_motion_failure_limit_stops_before_another_actor_call(self):
        decision = {"action": "tool", "tool": "move_to", "args": {}}
        actor = FakeActor(*([decision] * 3))
        tool = ToolDefinition(
            "move_to",
            "Move",
            {"type": "object"},
            lambda args, context: PerceptionExecution(
                lambda obs: ToolResult("error", error="No valid trajectory")
            ),
        )
        controller = self.controller(
            FakePlanner(plan("pick")), actor, [tool], max_consecutive_motion_failures=3
        )
        controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(controller.state.status, "failed")
        self.assertEqual(len(actor.contexts), 3)
        self.assertEqual(controller.state.steps, 0)
        self.assertIn("3 consecutive failed move_to", controller.stop_reason)
        self.assertEqual(controller.state.episode_history[-1]["event"], "abort")

    def test_successful_motion_resets_failure_limit(self):
        decision = {"action": "tool", "tool": "move_to", "args": {}}
        results = iter(
            [
                ToolResult("error", error="blocked"),
                ToolResult("success"),
                ToolResult("error", error="blocked"),
                ToolResult("error", error="blocked"),
            ]
        )
        actor = FakeActor(*([decision] * 4))
        tool = ToolDefinition(
            "move_to",
            "Move",
            {"type": "object"},
            lambda args, context: PerceptionExecution(lambda obs: next(results)),
        )
        controller = self.controller(
            FakePlanner(plan("pick")), actor, [tool], max_consecutive_motion_failures=2
        )
        controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(len(actor.contexts), 4)

    def test_infrastructure_errors_surface(self):
        controller = self.controller(
            FakePlanner(RuntimeError("Bad credentials")), FakeActor()
        )
        with self.assertRaisesRegex(RuntimeError, "credentials"):
            controller.control(observation())

    def test_bad_action_vectors_are_rejected(self):
        for action in [
            {},
            {"robot": [0]},
            {"robot": [float("nan"), 0]},
            {"robot": [2, 0]},
        ]:
            with self.subTest(action=action):
                tool = ToolDefinition(
                    "move",
                    "Move",
                    {"type": "object"},
                    lambda args, context: ActionSequence(
                        [action], lambda obs: ToolResult("success")
                    ),
                )
                controller = self.controller(
                    FakePlanner(plan("move")),
                    FakeActor({"action": "tool", "tool": "move", "args": {}}),
                    [tool],
                )
                with self.assertRaises(ValueError):
                    controller.control(observation())

    def test_missing_images_and_logical_initial_values_fail_before_model(self):
        planner = FakePlanner()
        controller = self.controller(planner, FakeActor())
        with self.assertRaisesRegex(ValueError, "Missing RGB"):
            controller.control({"joint_position": [1.0]})
        controller = VLMController(
            metadata(), planner=planner, actor=FakeActor(), tools=ToolRegistry()
        )
        with self.assertRaisesRegex(ValueError, "initial_logical_actions"):
            controller.control(observation())
        self.assertEqual(planner.contexts, [])

    def test_external_termination_preserves_outcome_and_stops_work(self):
        controller = self.controller(
            FakePlanner(plan("work")), FakeActor(), max_reasoning_steps=1
        )
        controller.control(observation())
        controller.on_step(observation())
        controller.on_episode_end("task_failure", observation())
        self.assertEqual(controller.state.status, "stopped")
        self.assertEqual(controller.stop_reason, "task_failure")
        controller.control(observation())

    def test_zero_budget_never_invokes_agents(self):
        controller = self.controller(FakePlanner(), FakeActor(), max_steps=0)
        controller.control(observation())
        self.assertTrue(controller.done)

    def test_tool_cannot_mutate_caller_observation_or_metadata(self):
        def mutate(obs):
            obs["joint_position"][0] = 99
            return ToolResult("success")

        obs = observation()
        original = deepcopy(obs)
        actor = FakeActor({"action": "tool", "tool": "inspect", "args": {}}, finish())
        self.controller(
            FakePlanner(plan("inspect")), actor, [self.perception(mutate)]
        ).control(obs)
        self.assertEqual(obs["joint_position"], original["joint_position"])

    def test_contracts_reject_nonfinite_extra_fields_and_ambiguous_ticks(self):
        with self.assertRaises(AgentResponseError):
            parse_decision(
                {"action": "tool", "tool": "move", "args": {"target": float("nan")}}
            )
        with self.assertRaises(AgentResponseError):
            parse_decision({"action": "finish", "reason": "done", "tool": "move"})
        with self.assertRaises(AgentResponseError):
            Plan.parse({"subgoals": [], "done": True})
        with self.assertRaises(ValueError):
            ToolTick(action={}, result=ToolResult("success"))


if __name__ == "__main__":
    unittest.main()
