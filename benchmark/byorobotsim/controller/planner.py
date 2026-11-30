"""Backend-neutral contract for observation-synchronized motion planning."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any, Protocol

import numpy as np


class Planner(Protocol):
    """Calculate motion on private state without advancing the live simulation."""

    joint_names: tuple[str, ...]

    def sync(self, obs: Mapping[str, Any]) -> None:
        """Refresh private planning state from the latest observation."""
        ...

    def joint_positions(self) -> dict[str, float]:
        """Return the configured arm's observed physical joint coordinates."""
        ...

    def joint_velocities(self) -> dict[str, float]:
        """Return configured arm velocities in radians/second or metres/second."""
        ...

    def forward_kinematics(self, targets: Mapping[str, float]) -> tuple[np.ndarray, np.ndarray]:
        """Return the tool position and WXYZ orientation at candidate joint targets."""
        ...

    def inverse_kinematics(
        self, position: np.ndarray, quaternion: np.ndarray | None = None
    ) -> dict[str, float]:
        """Solve a bounded tool goal without changing observed state."""
        ...

    def plan_joints(self, targets: Mapping[str, float]) -> list[dict[str, float]]:
        """Return collision-checked joint waypoints from the observed configuration."""
        ...

    def is_collision_free(self, targets: Mapping[str, float]) -> bool:
        """Check a candidate arm configuration against configured contact rules."""
        ...

    def gravity_compensation(self, joints: tuple[str, ...]) -> np.ndarray:
        """Return bias forces for the requested joints at the observed state."""
        ...
