"""Reverse the can heights while transferring all three from the right rack to the left rack."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class ReverseCansAcrossRackLevelsTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'reverse_cans_across_rack_levels'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
