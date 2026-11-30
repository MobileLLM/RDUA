"""Engine-neutral commands consumed by the observation-driven motion executor."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class Feedback:
    """Configure bounded joint tracking independently of task geometry."""

    integral_gain: float = 0.0
    integral_limit: float = 0.0
    gravity: bool = False
    velocity_feedforward: bool = False


@dataclass(frozen=True)
class JointTargets:
    """Track physical joint targets for one control interval."""

    targets: Mapping[str, float]
    grippers: Mapping[str, float] = field(default_factory=dict)
    feedback: Feedback = field(default_factory=Feedback)


@dataclass(frozen=True)
class Hold:
    """Keep the last joint targets for a duration measured in simulation seconds."""

    seconds: float
    grippers: Mapping[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class Settle:
    """Hold until configured joints stay within position and velocity tolerances.

    Tolerances are positive physical-unit scalars or mappings for every configured
    joint: radians and radians/second for angular joints, metres and metres/second
    for linear joints. An optional timeout raises TimeoutError on expiry.
    """

    position_tolerance: float | Mapping[str, float] = 0.015
    velocity_tolerance: float | Mapping[str, float] = 0.03
    stable_seconds: float = 0.3
    timeout_seconds: float | None = None


@dataclass(frozen=True)
class MoveJoints:
    """Follow a smooth joint segment, optionally with collision-checked planning."""

    targets: Mapping[str, float]
    seconds: float
    planned: bool = False
    grippers: Mapping[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class MoveTo:
    """Follow a tool position and optional WXYZ orientation using the planner."""

    position: np.ndarray
    quaternion: np.ndarray | None = None
    seconds: float = 1.0
    motion: str = "planned"


@dataclass(frozen=True)
class Gripper:
    """Change one logical gripper while holding the current arm targets."""

    name: str
    closure: float
    seconds: float = 1.0


MotionCommand = JointTargets | Hold | Settle | MoveJoints | MoveTo | Gripper
