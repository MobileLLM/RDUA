"""Debug event isolation, viewer updates, and real controller runner lifecycle."""

import unittest
from unittest.mock import Mock

import numpy as np

from controller.tools.motion.joints import add_joint_tools
from controller.vlm import VLMController
from controller.tools import ToolRegistry
from examples.experiments.cube_stack_vlm import run_episode
from tests.test_vlm_controller import FakeActor, FakePlanner, finish, metadata, observation, plan


def make_controller(*, observer=None, actor=None, steps=3):
    context = metadata(steps)
    registry = add_joint_tools(ToolRegistry(), context, {"gripper": -1.0})
    return VLMController(
        context, planner=FakePlanner(plan("move")),
        actor=actor or FakeActor({"action": "tool", "tool": "command_joints", "args": {
            "joint_deltas": {"joint": 0.1}, "grippers": {"gripper": 1.0}, "steps": 2,
        }}, finish()), tools=registry, initial_logical_actions={"gripper": -1.0},
        observer=observer,
    )


class DebugEventTests(unittest.TestCase):
    def test_events_include_final_frame_tool_result_and_completion(self):
        events = []
        controller = make_controller(observer=events.append)
        first = controller.control(observation())
        self.assertAlmostEqual(first["robot"][0], 0.55)
        self.assertEqual(first["robot"][1], 1.0)
        controller.on_step(observation(50, 1.05))
        second = controller.control(observation(50, 1.05))
        np.testing.assert_array_equal(first["robot"], second["robot"])
        controller.on_step(observation(100, 1.1))
        controller.control(observation(100, 1.1))
        controller.on_episode_end("controller_done", observation(100, 1.1))
        kinds = [event["event"] for event in events]
        self.assertLess(kinds.index("planner_request"), kinds.index("plan"))
        self.assertIn("tool_result", kinds)
        self.assertIn("completed", kinds)
        self.assertEqual(events[-1]["state"]["external_stop_reason"], "controller_done")
        self.assertEqual(events[-1]["state"]["subgoal_index"], 1)
        self.assertEqual(events[-1]["images"][0].step, 2)
        np.testing.assert_array_equal(events[-1]["images"][0].pixels, observation(100)["camera_rgb"]["front"])
        # Stored events are snapshots, not references to later controller state.
        planned = next(event for event in events if event["event"] == "plan")
        self.assertEqual(planned["state"]["subgoal_index"], 0)
        self.assertEqual(planned["state"]["tool_history"], [])

    def test_observer_cannot_mutate_controller_or_break_control(self):
        def mutate(event):
            event["state"]["subgoals"].clear()
            raise RuntimeError("viewer disconnected")

        controller = make_controller(observer=mutate, actor=FakeActor(finish()))
        with self.assertWarnsRegex(RuntimeWarning, "viewer disconnected"):
            controller.control(observation())
        self.assertTrue(controller.done)
        self.assertEqual(len(controller.state.subgoals), 1)

    def test_replan_and_validation_feedback_are_visible(self):
        events = []
        controller = make_controller(observer=events.append, actor=FakeActor(
            {"action": "tool", "tool": "unknown", "args": {}},
            {"action": "replan", "reason": "Try again"}, finish(),
        ))
        controller.planner = FakePlanner(plan("old"), plan("new"))
        controller.control(observation())
        self.assertTrue(any(event["event"] == "validation_error" for event in events))
        plans = [event for event in events if event["event"] == "plan"]
        self.assertEqual([event["state"]["plan_revision"] for event in plans], [1, 2])
        self.assertEqual(plans[-1]["state"]["subgoals"][0]["id"], "new")

    def test_gripper_persists_across_joint_commands(self):
        context = metadata()
        registry = add_joint_tools(ToolRegistry(), context, {"gripper": -1.0})
        close = registry.start("command_joints", {
            "joint_deltas": {}, "grippers": {"gripper": 1.0}, "steps": 1,
        }, context)
        close.advance(observation())
        self.assertIsNotNone(close.advance(observation()).result)
        move = registry.start("command_joints", {
            "joint_deltas": {"joint": -0.1}, "grippers": {}, "steps": 1,
        }, context)
        self.assertEqual(move.advance(observation()).action["robot"][1], 1.0)

    def test_runner_respects_success_and_does_not_step_after_actor_completion(self):
        env = Mock()
        env.action_space.contains.return_value = True
        env.step.return_value = (observation(77), 1.0, True, False, {"success": True})
        controller = make_controller()
        report = run_episode(env, controller, observation(), {})
        self.assertEqual(report["reason"], "success")
        self.assertTrue(report["success"])
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")
        env.step.assert_called_once()
        env.reset_mock()
        controller = make_controller(actor=FakeActor(finish()))
        report = run_episode(env, controller, observation(), {})
        self.assertEqual(report["reason"], "controller_done")
        self.assertFalse(report["success"])
        env.step.assert_not_called()

    def test_runner_publishes_errors_and_interrupts_tool(self):
        env = Mock()
        env.action_space.contains.return_value = True
        env.step.side_effect = RuntimeError("simulator error")
        events = []
        controller = make_controller(observer=events.append)
        with self.assertRaisesRegex(RuntimeError, "simulator error"):
            run_episode(env, controller, observation(), {}, observer=events.append)
        self.assertEqual(controller.state.external_stop_reason, "error")
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")
        self.assertTrue(any(event["event"] == "runner_error" for event in events))


if __name__ == "__main__":
    unittest.main()
