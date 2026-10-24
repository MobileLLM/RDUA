"""Debug event isolation, viewer updates, and real controller runner lifecycle."""

import unittest

import numpy as np

from controller.tools import ToolRegistry
from controller.tools.motion.joints import add_joint_tools
from tests.support.agents import (
    FakeActor,
    FakePlanner,
    finish,
    make_controller,
    metadata,
    observation,
    plan,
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
        np.testing.assert_array_equal(
            events[-1]["images"][0].pixels, observation(100)["camera_rgb"]["front"]
        )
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
        controller = make_controller(
            observer=events.append,
            actor=FakeActor(
                {"action": "tool", "tool": "unknown", "args": {}},
                {"action": "replan", "reason": "Try again"},
                finish(),
            ),
        )
        controller.planner = FakePlanner(plan("old"), plan("new"))
        controller.control(observation())
        self.assertTrue(any(event["event"] == "validation_error" for event in events))
        plans = [event for event in events if event["event"] == "plan"]
        self.assertEqual([event["state"]["plan_revision"] for event in plans], [1, 2])
        self.assertEqual(plans[-1]["state"]["subgoals"][0]["id"], "new")

    def test_gripper_persists_across_joint_commands(self):
        context = metadata()
        registry = add_joint_tools(ToolRegistry(), context, {"gripper": -1.0})
        close = registry.start(
            "command_joints",
            {
                "joint_deltas": {},
                "grippers": {"gripper": 1.0},
                "steps": 1,
            },
            context,
        )
        close.advance(observation())
        self.assertIsNotNone(close.advance(observation()).result)
        move = registry.start(
            "command_joints",
            {
                "joint_deltas": {"joint": -0.1},
                "grippers": {},
                "steps": 1,
            },
            context,
        )
        self.assertEqual(move.advance(observation()).action["robot"][1], 1.0)


if __name__ == "__main__":
    unittest.main()
