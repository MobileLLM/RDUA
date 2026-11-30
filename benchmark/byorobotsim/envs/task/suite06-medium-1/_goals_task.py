"""Read explicit three-can shelf goals from each suite's task document."""

from __future__ import annotations

from dataclasses import replace

import numpy as np

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.spatial import rotate_vec

from ._arrangement_task import CanArrangementTask


class ShelfGoalsTask(CanArrangementTask):
    """Require each colored can on its shelf, with any requested relative ordering."""

    GOAL_OFFSETS: dict[str, tuple[float, float, float]]
    GOAL_RADIUS_M = None
    FRONT_TO_REAR: tuple[str, ...] = ()

    def target_placements(self) -> dict[str, tuple[str, tuple]]:
        """Resolve immutable named shelf destinations and region-local goal offsets."""
        bindings = self.task_document["region_bindings"]
        return {identifier: (bindings[f"{identifier.removesuffix('_can')}_goal"], self.GOAL_OFFSETS[identifier])
                for identifier in self.CAN_IDS}

    def evaluate_task(self) -> TaskEvaluation:
        """Accept whole-shelf goals and compare ordered cans along the live shelf axis."""
        result = super().evaluate_task()
        if not self.FRONT_TO_REAR:
            return result
        placements = self.target_placements()
        region = placements[self.FRONT_TO_REAR[0]][0]
        target, quaternion = self.surface_pose(region)
        rear_axis = np.asarray(rotate_vec(quaternion, (0., 1., 0.)))
        positions = [float(np.dot(np.asarray(self.runtime.entity_pose(identifier).position) - target, rear_axis))
                     for identifier in self.FRONT_TO_REAR]
        ordered = bool(np.isfinite(positions).all() and np.all(np.diff(positions) > 1e-5))
        success = bool(result.success and ordered)
        return replace(result, reward=float(success and not self._success_awarded), success=success,
                       metrics={**result.metrics, "front_to_rear": {"identifiers": self.FRONT_TO_REAR,
                                "positions_m": positions, "ordered": ordered}})
