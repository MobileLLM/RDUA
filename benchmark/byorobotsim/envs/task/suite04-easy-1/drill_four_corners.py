"""Drill holes of the four corners."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillFourCornersTask(DrillingTask):
    """Fully insert into all four corner holes (1, 3, 7, 9) and touch each bottom, in any order."""

    TASK_ID = "drill_four_corners"
    TARGET_HOLES = (1, 3, 7, 9)
