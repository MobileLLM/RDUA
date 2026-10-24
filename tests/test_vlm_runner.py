"""Controller lifecycle in the shared episode runner with a fake simulator."""

import signal
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from controller.simulation import run_episode
from controller.tools import ToolRegistry
from controller.vlm import VLMController
from tests.support.agents import (
    FakeActor,
    FakePlanner,
    finish,
    make_controller,
    metadata,
    observation,
    plan,
)


class RunnerLifecycleTests(unittest.TestCase):
    def environment(self, *, success=False):
        env = Mock()
        env.action_space.contains.return_value = True
        env.step.return_value = (
            observation(77),
            1.0,
            success,
            False,
            {"success": success},
        )
        return env

    def test_final_finish_does_not_apply_placeholder_or_claim_evaluator_success(self):
        env = self.environment()
        controller = make_controller(actor=FakeActor(finish()))

        report = run_episode(env, controller, observation(), {})

        self.assertEqual(report["reason"], "controller_done")
        self.assertEqual(report["steps"], 0)
        self.assertFalse(report["success"])
        self.assertEqual(controller.state.status, "completed")
        env.step.assert_not_called()

    def test_runner_enforces_exact_budget_and_notifies_controller(self):
        max_steps = 2
        env = self.environment()
        controller = VLMController(
            metadata(max_steps),
            planner=FakePlanner(*[plan("work")] * max_steps),
            actor=FakeActor(*[{"action": "replan", "reason": "Try again"}] * max_steps),
            tools=ToolRegistry(),
            max_reasoning_steps=1,
            initial_logical_actions={"gripper": -1.0},
        )

        report = run_episode(env, controller, observation(), {})

        self.assertEqual(report["steps"], max_steps)
        self.assertEqual(env.step.call_count, max_steps)
        self.assertEqual(controller.state.steps, max_steps)
        self.assertEqual(controller.state.status, "budget_exhausted")
        self.assertEqual(controller.state.external_stop_reason, "step_limit")

    def test_environment_success_interrupts_active_tool(self):
        env = self.environment(success=True)
        controller = make_controller()

        report = run_episode(env, controller, observation(), {})

        self.assertEqual(report["reason"], "success")
        self.assertTrue(report["success"])
        self.assertEqual(report["steps"], 1)
        self.assertEqual(controller.state.external_stop_reason, "success")
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")
        env.step.assert_called_once()

    def test_runner_publishes_errors_and_interrupts_tool(self):
        env = self.environment()
        env.step.side_effect = RuntimeError("simulator error")
        events = []
        controller = make_controller(observer=events.append)

        with self.assertRaisesRegex(RuntimeError, "simulator error"):
            run_episode(env, controller, observation(), {}, observer=events.append)

        self.assertEqual(controller.state.external_stop_reason, "error")
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")
        self.assertTrue(any(event["event"] == "runner_error" for event in events))


class EpisodeDeadlineTests(unittest.TestCase):
    def test_wall_time_limit_interrupts_active_tool(self):
        from controller.tools import PerceptionExecution, ToolDefinition, ToolRegistry
        from controller.vlm import VLMController
        from tests.support.agents import (
            FakeActor,
            FakePlanner,
            metadata,
            observation,
            plan,
        )

        registry = ToolRegistry(
            [
                ToolDefinition(
                    "slow",
                    "Slow tool",
                    {"type": "object"},
                    lambda args, context: PerceptionExecution(
                        lambda obs: time.sleep(2)
                    ),
                )
            ]
        )
        controller = VLMController(
            metadata(),
            planner=FakePlanner(plan("pick")),
            tools=registry,
            actor=FakeActor({"action": "tool", "tool": "slow", "args": {}}),
            initial_logical_actions={"gripper": -1.0},
        )
        env = Mock()
        report = run_episode(env, controller, observation(), {}, wall_time_limit=0.05)
        self.assertEqual(report["reason"], "wall_time_limit")
        self.assertEqual(report["controller_status"], "budget_exhausted")
        self.assertEqual(controller.state.tool_history[-1]["status"], "interrupted")
        self.assertEqual(controller.state.tool_history[-1]["error"], "wall_time_limit")
        self.assertIsNone(controller.state.active_tool)
        env.step.assert_not_called()

    def test_wall_time_limit_interrupts_worker_wait_and_restores_alarm(self):
        state = SimpleNamespace(steps=0, status="running")
        controller = SimpleNamespace(
            context={},
            max_steps=10,
            state=state,
            done=False,
            control=lambda obs: {},
            on_step=Mock(),
            on_episode_end=Mock(),
        )
        env = SimpleNamespace(
            action_space=SimpleNamespace(contains=lambda action: True),
            step=Mock(side_effect=lambda action: time.sleep(2)),
        )
        previous_handler = signal.getsignal(signal.SIGALRM)
        events = []
        report = run_episode(
            env, controller, {}, {}, observer=events.append, wall_time_limit=0.05
        )
        self.assertEqual(report["reason"], "wall_time_limit")
        self.assertFalse(report["success"])
        self.assertLess(report["timing"]["session_wall_seconds"], 1)
        controller.on_episode_end.assert_called_once_with("wall_time_limit", {})
        controller.on_step.assert_not_called()
        self.assertTrue(events[-1]["truncated"])
        self.assertEqual(signal.getsignal(signal.SIGALRM), previous_handler)
        self.assertEqual(signal.getitimer(signal.ITIMER_REAL), (0, 0))


if __name__ == "__main__":
    unittest.main()
