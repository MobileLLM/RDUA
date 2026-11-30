"""Drill holes on the top row."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillTopRowTask(DrillingTask):
    """Fully insert into all three top-row holes (1, 2, 3) and touch each bottom, in any order."""

    TASK_ID = "drill_top_row"
    TARGET_HOLES = (1, 2, 3)
