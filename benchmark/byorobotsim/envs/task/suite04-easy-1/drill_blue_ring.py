"""Drill the hole with the blue ring."""

from __future__ import annotations

from ._drilling_task import DrillingTask


class DrillBlueRingTask(DrillingTask):
    """Fully insert into the blue-ringed hole (6) and physically touch its bottom."""

    TASK_ID = "drill_blue_ring"
    TARGET_HOLES = (6,)
    BLUE_RING_HOLE = 6
