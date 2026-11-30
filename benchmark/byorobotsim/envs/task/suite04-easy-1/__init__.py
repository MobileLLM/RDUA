"""Six diverse passive-driller tasks for workspace 04_wall_drilling."""

from __future__ import annotations

from .drill_hole_5_and_withdraw import DrillHole5AndWithdrawTask
from .drill_top_row import DrillTopRowTask
from .drill_four_corners import DrillFourCornersTask
from .drill_blue_ring import DrillBlueRingTask
from .drill_left_to_right_diagonal import DrillLeftToRightDiagonalTask
from .drill_center_and_below import DrillCenterAndBelowTask

TASK_TYPES = (
    DrillHole5AndWithdrawTask,
    DrillTopRowTask,
    DrillFourCornersTask,
    DrillBlueRingTask,
    DrillLeftToRightDiagonalTask,
    DrillCenterAndBelowTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
