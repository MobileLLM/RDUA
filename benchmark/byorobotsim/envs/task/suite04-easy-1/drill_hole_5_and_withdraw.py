"""Drill hole 5 and withdraw."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillHole5AndWithdrawTask(DrillingTask):
    """Fully insert into hole 5, touch its bottom, then withdraw the entire rod at least 5 mm in front of the panel."""

    TASK_ID = "drill_hole_5_and_withdraw"
    TARGET_HOLES = (5,)
    REQUIRE_WITHDRAWAL = True
