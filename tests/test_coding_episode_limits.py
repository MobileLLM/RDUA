"""Check difficulty budgets and final scoring beyond the old 60-second cap."""

from __future__ import annotations

from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from gymnasium import spaces
import numpy as np

from byorobotsim.controller import BaseController
from codesign.cli import parse_args
from codesign.config import RunConfig
from codesign.evaluation import Evaluator


class _Controller(BaseController):
    """Return a valid stationary action without starting a worker process."""

    log_truncated = log_failed = False

    def control(self, observation):
        """Keep the test joint stationary."""
        return {"robot": np.zeros(1)}

    def close(self):
        """Release this resource-free controller."""


class _Environment:
    """Leave truncation to the runner so its time cap is exercised."""

    control_timestep = 0.02
    action_space = spaces.Dict({"robot": spaces.Box(-1, 1, shape=(1,), dtype=np.float64)})

    def __init__(self, seconds):
        """Expose the selected environment horizon."""
        self.gym_config = SimpleNamespace(max_episode_time_sec=seconds)

    def reset(self, **kwargs):
        """Start with no success or failure."""
        return {"joint_effort": np.zeros(1)}, {}

    def step(self, action):
        """Allow every step until the runner stops the episode."""
        return {"joint_effort": np.zeros(1)}, 0.0, False, False, {}

    def close(self):
        """Release this resource-free environment."""


class CodingEpisodeLimitTests(unittest.TestCase):
    """Verify defaults, shorter overrides, and actual final-scoring horizons."""

    def setUp(self):
        """Keep all output paths outside the repository."""
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def config(self, difficulty, **overrides):
        """Construct settings for one difficulty without reading benchmark assets."""
        return RunConfig(suite=f"suite07-{difficulty}-1", layout="layout01", style="style01",
                         model="unused", output=self.root / difficulty, **overrides)

    def test_defaults_and_cli_follow_suite_difficulty(self):
        """Resolve both direct and CLI defaults before any runtime setup."""
        for difficulty, seconds, trials in (("easy", 30.0, 100), ("medium", 60.0, 200), ("hard", 90.0, 500)):
            with self.subTest(difficulty=difficulty):
                config = self.config(difficulty)
                self.assertEqual(config.episode_seconds, seconds)
                self.assertEqual(config.max_trials, trials)
                self.assertEqual(config.wall_seconds, 3600)
                arguments = ["--suite", config.suite, "--layout", config.layout,
                             "--style", config.style, "--model", config.model,
                             "--output", str(config.output)]
                parsed = parse_args(arguments)
                self.assertEqual(parsed.episode_seconds, seconds)
                self.assertEqual(parsed.max_trials, trials)
                self.assertEqual(parsed.wall_seconds, 3600)
                self.assertEqual(parse_args(arguments + ["--episode-seconds", "0.06"]).episode_seconds, 0.06)
                self.assertEqual(parse_args(arguments + ["--max-trials", "7"]).max_trials, 7)
                self.assertEqual(self.config(difficulty, max_trials=7).max_trials, 7)

    def test_trial_budget_overrides_require_positive_integers(self):
        """Keep explicit trial budgets validated after resolving difficulty defaults."""
        for difficulty in ("easy", "medium", "hard"):
            for invalid in (0, -1, 1.5, True):
                with self.subTest(difficulty=difficulty, trials=invalid):
                    with self.assertRaisesRegex(ValueError, "--max-trials"):
                        self.config(difficulty, max_trials=invalid)

    def test_overrides_respect_difficulty_cap_and_control_interval(self):
        """Reject excessive, nonfinite and partial-step horizons for every difficulty."""
        for difficulty, seconds in (("easy", 30.0), ("medium", 60.0), ("hard", 90.0)):
            self.assertEqual(self.config(difficulty, episode_seconds=seconds).episode_seconds, seconds)
            for invalid in (seconds + 0.02, 0, -0.02, 0.03, float("nan"), float("inf")):
                with self.subTest(difficulty=difficulty, seconds=invalid):
                    with self.assertRaisesRegex(ValueError, "--episode-seconds"):
                        self.config(difficulty, episode_seconds=invalid)

    def test_final_scoring_runs_to_each_difficulty_limit(self):
        """Exercise the evaluator and shared runner, including all 4,500 hard-task steps."""
        for difficulty, seconds, steps in (("easy", 30.0, 1500), ("medium", 60.0, 3000), ("hard", 90.0, 4500)):
            with self.subTest(difficulty=difficulty):
                config = self.config(difficulty)
                config.result_dir.mkdir(parents=True)
                (config.sandbox_dir / "private").mkdir(parents=True)
                (config.result_dir / "robot_1.yaml").touch()
                (config.result_dir / "mount.yaml").write_text("robots: {robot: {robot: robot}}\n", encoding="utf-8")
                suite = SimpleNamespace(
                    cameras=(), make_environment=lambda *args, **kwargs: _Environment(seconds),
                    controller_context=lambda *args: {}, metrics=lambda info: {},
                )
                evaluator = Evaluator(config, suite)
                evaluator._episodes["hold", 100] = evaluator._empty_episode("hold", 100, "not_scored")
                with patch("codesign.evaluation.evaluator.IsolatedController",
                           side_effect=lambda context, *args, **kwargs: _Controller(context)):
                    row = evaluator._evaluate_episode("hold", 100)
                self.assertEqual(row["steps"], steps)
                self.assertEqual(row["simulated_seconds"], seconds)
                self.assertEqual(row["stop_reason"], "truncated")
                self.assertTrue(row["completed"])


if __name__ == "__main__":
    unittest.main()
