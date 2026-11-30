"""Gather all three cans on the left or right rack where red initially rests."""

from __future__ import annotations

from byorobotsim.sim import TaskEvaluation

from ..suite06_medium_1._arrangement_task import CanArrangementTask


class MoveAllCansToRedRackTask(CanArrangementTask):
    """Accept any shelf level on red's original rack, with every can safely resting."""

    TASK_ID = "move_all_cans_to_red_rack"

    def target_placements(self) -> dict[str, tuple[str, tuple]]:
        """Expose the three acceptable rack shelf frames, ordered by level."""
        side = self.source_regions["red_can"].split("_", 1)[0]
        return {identifier: (f"{side}_shelf_level{level:02d}", (0., 0., 0.))
                for level, identifier in enumerate(self.CAN_IDS, 1)}

    def evaluate_task(self) -> TaskEvaluation:
        """Require all cans on red's starting rack, independently of their levels."""
        regions = [region for region, _ in self.target_placements().values()]
        candidates = {identifier: {region: self.placement_metrics(identifier, region) for region in regions}
                      for identifier in self.CAN_IDS}
        invalid = any(not item["valid"] for checks in candidates.values() for item in checks.values())
        success = not invalid and all(any(item["placed"] for item in checks.values()) for checks in candidates.values())
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
                              metrics=candidates, language_feedback="Invalid can state." if invalid else "")
