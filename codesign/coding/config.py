"""Typed settings and basic validation for one coding experiment."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import re
from zoneinfo import ZoneInfo


REASONING_EFFORTS = ("minimal", "low", "medium", "high", "xhigh")
ROBOT_KINDS = ("modular", "franka", "adaptive-franka", "ur5")
INPUT_TYPES = ("ground_truth", "rgbd")
CONTROLLER_APIS = ("motion", "base")
CONTROL_TIMESTEP = 0.02
EPISODE_SECONDS_BY_DIFFICULTY = {"easy": 30.0, "medium": 60.0, "hard": 90.0}
MAX_TRIALS_BY_DIFFICULTY = {"easy": 100, "medium": 200, "hard": 500}
VIDEO_FRAME_RATES = (1, 2, 5, 10, 25, 50)
DEFAULT_OUTPUT_ROOT = Path(__file__).resolve().parents[2] / ".log/codesign/coding"


def default_output(suite: str, layout: str, style: str) -> Path:
    """Choose a repository-local run path without creating any directories."""
    if suite in {".", ".."} or Path(suite).name != suite:
        raise ValueError("--suite must be a single identifier")
    pair = ""
    for name, identifier, prefix in (("layout", layout, "L"), ("style", style, "S")):
        match = re.fullmatch(rf"{name}([0-9]+)", identifier)
        if match is None:
            raise ValueError(f"--{name} must use {name}NN when --output is omitted")
        pair += prefix + match[1].zfill(2)
    timestamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%dT%H%M%S.%f%z")
    return DEFAULT_OUTPUT_ROOT / suite / pair / timestamp


@dataclass(frozen=True)
class RunConfig:
    """Validated run settings, without benchmark lookup or filesystem creation."""

    suite: str
    layout: str
    style: str
    model: str
    output: Path
    reasoning_effort: str = "high"
    auth_file: Path | None = None
    trial_seeds: tuple[int, ...] = (0,)
    score_seeds: tuple[int, ...] = (100, )
    episode_seconds: float | None = None
    wall_seconds: int = 3600
    max_trials: int | None = None
    controller_timeout: int = 30
    robot_kind: str = "modular"
    video_fps: int = 25
    score_workers: int = 16
    token_prices: tuple[float, float, float] | None = None
    input_type: str = "ground_truth"
    controller_api: str = "motion"

    def __post_init__(self) -> None:
        for name in ("suite", "layout", "style", "model"):
            value = getattr(self, name)
            if not value or any(character.isspace() for character in value):
                raise ValueError(f"--{name} must be one nonempty identifier without whitespace")
        if self.reasoning_effort not in REASONING_EFFORTS:
            raise ValueError(f"--reasoning-effort must be one of {', '.join(REASONING_EFFORTS)}")
        if self.robot_kind not in ROBOT_KINDS:
            raise ValueError(f"--robot-kind must be one of {', '.join(ROBOT_KINDS)}")
        if self.input_type not in INPUT_TYPES:
            raise ValueError(f"--input-type must be one of {', '.join(INPUT_TYPES)}")
        if self.controller_api not in CONTROLLER_APIS:
            raise ValueError(f"--controller-api must be one of {', '.join(CONTROLLER_APIS)}")
        if type(self.video_fps) is not int or self.video_fps not in VIDEO_FRAME_RATES:
            raise ValueError(f"--video-fps must be one of {', '.join(map(str, VIDEO_FRAME_RATES))}")
        if self.token_prices is not None:
            prices = tuple(self.token_prices)
            if len(prices) != 3 or any(
                type(price) not in (int, float) or not math.isfinite(price) or price < 0
                for price in prices
            ):
                raise ValueError("--token-prices requires three finite nonnegative USD rates per million tokens")
            object.__setattr__(self, "token_prices", prices)

        suite_match = re.fullmatch(r"suite[0-9]{2}-(easy|medium|hard)-[1-9][0-9]*", self.suite)
        if suite_match is None:
            raise ValueError("--suite must use suiteNN-(easy|medium|hard)-N")
        if self.max_trials is None:
            object.__setattr__(self, "max_trials", MAX_TRIALS_BY_DIFFICULTY[suite_match[1]])

        for name in ("wall_seconds", "max_trials", "controller_timeout", "score_workers"):
            value = getattr(self, name)
            if type(value) is not int or value <= 0:
                flag = "--" + name.replace("_", "-")
                raise ValueError(f"{flag} must be a positive integer")

        episode_limit = EPISODE_SECONDS_BY_DIFFICULTY[suite_match[1]]
        if self.episode_seconds is None:
            object.__setattr__(self, "episode_seconds", episode_limit)
        if not math.isfinite(self.episode_seconds) or not 0 < self.episode_seconds <= episode_limit:
            raise ValueError(
                f"--episode-seconds must be finite, positive, and at most {episode_limit:g} "
                f"for {suite_match[1]} tasks"
            )
        steps = self.episode_seconds / CONTROL_TIMESTEP
        if round(steps) < 1 or not math.isclose(steps, round(steps), rel_tol=0, abs_tol=1e-8):
            raise ValueError("--episode-seconds must be a positive multiple of 0.02")

        for name in ("trial_seeds", "score_seeds"):
            seeds = tuple(getattr(self, name))
            flag = "--" + name.replace("_", "-")
            if not seeds or any(type(seed) is not int or seed < 0 for seed in seeds):
                raise ValueError(f"{flag} must contain nonnegative integers and cannot be empty")
            if len(seeds) != len(set(seeds)):
                raise ValueError(f"{flag} must not contain duplicate seeds")
            object.__setattr__(self, name, seeds)
        if set(self.trial_seeds).intersection(self.score_seeds):
            raise ValueError("--trial-seeds and --score-seeds must be disjoint")

        output = self.output.expanduser().absolute()
        if output.exists() or output.is_symlink():
            raise ValueError(f"--output must be a fresh path; already exists: {output}")
        object.__setattr__(self, "output", output)
        if self.auth_file is not None:
            object.__setattr__(self, "auth_file", self.auth_file.expanduser().absolute())

    @property
    def sandbox_dir(self) -> Path:
        """Root for exported inputs, agent work/state, sockets, and private run logs."""
        return self.output / "sandbox"

    @property
    def result_dir(self) -> Path:
        """Root for the frozen submission, final videos, results, and report."""
        return self.output / "result"
