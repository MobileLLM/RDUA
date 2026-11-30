"""Drill the center hole and the hole directly below it."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillCenterAndBelowTask(DrillingTask):
    """Require full-depth rod insertion and backing contact in both holes 5 and 8."""

    TASK_ID = "drill_center_and_below"
    TARGET_HOLES = (5, 8)
