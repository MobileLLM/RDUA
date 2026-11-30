"""Move red to right level 1, blue to left level 2, and green to right level 3."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class DistributeCansAcrossBothRacksTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'distribute_cans_across_both_racks'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
