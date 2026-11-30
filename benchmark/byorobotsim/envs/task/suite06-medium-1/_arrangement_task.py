"""Shared observations and simultaneous goals for shelf-can arrangements."""

from __future__ import annotations

from typing import Any, Mapping

from gymnasium import spaces
import numpy as np

from byorobotsim.sim import TaskEvaluation

from ._can_task import CanTask
from .._observations import frame_array


class CanArrangementTask(CanTask):
    """Evaluate three stable cans against exact slots or task-defined rack goals."""

    ADAPT_CORNERS = False
    GOAL_RADIUS_M: float | None = .045
    GOAL_RADII_M: dict[str, float | None] = {}
    GOAL_SIZE_M: tuple[float, float] | None = None

    def __init__(self, **kwargs: Any) -> None:
        """Expose every can and all three task goal frames to privileged policies."""
        super().__init__(**kwargs)
        self.extend_observation_space({
            "can_frames": spaces.Box(-np.inf, np.inf, (3, 7), dtype=np.float32),
            "target_frames": spaces.Box(-np.inf, np.inf, (3, 7), dtype=np.float32),
        })

    def target_placements(self) -> dict[str, tuple[str, tuple]]:
        """Return the canonical scenario-order source positions as goal anchors."""
        return {identifier: (self.source_regions[identifier], self.source_offsets[identifier])
                for identifier in self.CAN_IDS}

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Report red, blue, green can frames and the task's three goal frames."""
        poses = [self.runtime.entity_pose(identifier) for identifier in self.CAN_IDS]
        return {"can_frames": np.asarray([frame_array(pose.position, pose.quaternion) for pose in poses]),
                "target_frames": np.asarray([frame_array(*self.surface_pose(region, offset))
                                             for region, offset in self.target_placements().values()])}

    def evaluate_task(self) -> TaskEvaluation:
        """Require all three marked or slotted placements at the same instant."""
        metrics = {}
        for identifier, (region, offset) in self.target_placements().items():
            metrics[identifier] = self.placement_metrics(identifier, region, offset=offset,
                                                        radius=self.GOAL_RADII_M.get(identifier, self.GOAL_RADIUS_M),
                                                        size_m=self.GOAL_SIZE_M)
        invalid = any(not item["valid"] for item in metrics.values())
        success = not invalid and all(item["placed"] for item in metrics.values())
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
                              metrics=metrics, language_feedback="Invalid can state." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report the immutable goal anchors and physical arrangement diagnostics."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID,
                "target_placements": self.target_placements()}
