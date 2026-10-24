"""Timing math and statistics must remain correct across episode boundaries."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from controller.simulation import run_episode
from controller.viewer.statistics import EpisodeStatistics


class EpisodeStatisticsTests(unittest.TestCase):
    def test_calls_survive_history_changes_and_interruptions_without_duplicates(self):
        stats = EpisodeStatistics()
        call = dict(
            call_id=1, tool="move", status="running", start_step=0, end_step=None
        )
        stats.update(dict(event="tool_start", state=dict(tool_history=[call])))
        call.update(status="success", end_step=10, duration_seconds=2)
        stats.update(dict(event="tool_result", state=dict(tool_history=[call])))
        second = dict(
            call_id=2,
            tool="move",
            status="interrupted",
            start_step=10,
            end_step=12,
            duration_seconds=1,
        )
        for _ in range(2):
            stats.update(dict(event="episode_end", state=dict(tool_history=[second])))
        row = stats.snapshot()["tools"]["move"]
        self.assertEqual(
            (row["calls"], row["success"], row["interrupted"], row["running"]),
            (2, 1, 1, 0),
        )
        self.assertEqual((row["wall_seconds"], row["steps"]), (3, 12))
        stats.update(dict(event="episode_start"))
        self.assertEqual(stats.snapshot()["tool_calls"], 0)

    def test_model_usage_and_failed_request_latency(self):
        stats = EpisodeStatistics()
        stats.update(dict(event="model_request", role="actor"))
        stats.update(
            dict(
                event="model_response",
                role="actor",
                duration_seconds=3,
                usage=dict(
                    input_tokens=20,
                    output_tokens=10,
                    input_tokens_details=dict(cached_tokens=5),
                    output_tokens_details=dict(reasoning_tokens=4),
                ),
            )
        )
        stats.update(dict(event="model_request", role="actor"))
        stats.update(dict(event="model_error", role="actor", duration_seconds=2))
        row = stats.snapshot()["models"]["actor"]
        self.assertEqual(
            (row["requests"], row["responses"], row["errors"], row["wall_seconds"]),
            (2, 1, 1, 5),
        )
        self.assertEqual(
            (
                row["input_tokens"],
                row["output_tokens"],
                row["cached_tokens"],
                row["reasoning_tokens"],
            ),
            (20, 10, 5, 4),
        )

    def test_runner_timing_distinguishes_thinking_from_simulation(self):
        clock = [0.0]
        state = SimpleNamespace(steps=0, status="running")

        def control(obs):
            clock[0] += 3
            return {}

        def step(action):
            clock[0] += 0.2
            return {}, 1, False, False, {}

        def on_step(obs):
            state.steps += 1

        controller = SimpleNamespace(
            context={"control_timestep": 0.1},
            max_steps=10,
            state=state,
            done=False,
            control=control,
            on_step=on_step,
            on_episode_end=lambda *args: None,
        )
        env = SimpleNamespace(
            action_space=SimpleNamespace(contains=lambda action: True), step=step
        )
        events = []
        with patch(
            "controller.simulation.time.monotonic", side_effect=lambda: clock[0]
        ):
            report = run_episode(env, controller, {}, {}, observer=events.append)
        timing = report["timing"]
        self.assertAlmostEqual(timing["session_wall_seconds"], 32)
        self.assertAlmostEqual(timing["execution_wall_seconds"], 2)
        self.assertAlmostEqual(timing["simulated_seconds"], 1)
        self.assertAlmostEqual(timing["wall_seconds_per_simulated_second"], 2)
        self.assertAlmostEqual(timing["realtime_factor"], 0.5)
        self.assertEqual(events[-1]["timing"], timing)
        controller.max_steps = 0
        with patch("controller.simulation.time.monotonic", return_value=0):
            timing = run_episode(env, controller, {}, {})["timing"]
        self.assertIsNone(timing["mean_step_wall_seconds"])
        self.assertIsNone(timing["wall_seconds_per_simulated_second"])
