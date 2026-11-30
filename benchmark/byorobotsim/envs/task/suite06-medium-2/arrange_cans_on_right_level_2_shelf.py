"""Arrange red, green, and blue from front to rear on right shelf level 2."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class ArrangeCansOnRightLevel2ShelfTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'arrange_cans_on_right_level_2_shelf'
    FRONT_TO_REAR = ('red_can', 'green_can', 'blue_can')
    GOAL_OFFSETS = {'red_can': (0.0, -0.3, 0.0), 'blue_can': (0.0, 0.3, 0.0), 'green_can': (0.0, 0.0, 0.0)}
