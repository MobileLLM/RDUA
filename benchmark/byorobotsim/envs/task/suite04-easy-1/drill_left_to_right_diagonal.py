"""Drill holes forming the left-to-right diagonal."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillLeftToRightDiagonalTask(DrillingTask):
    """Fully insert into the top-left, center, and bottom-right holes (1, 5, 9), touching each bottom in any order."""

    TASK_ID = "drill_left_to_right_diagonal"
    TARGET_HOLES = (1, 5, 9)
