"""Arrange the red, blue, and green cans from front to rear on left shelf level 2."""

from __future__ import annotations

from ._goals_task import ShelfGoalsTask


class GatherCansOnLeftLevel2ShelfTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'gather_cans_on_left_level_2_shelf'
    FRONT_TO_REAR = ('red_can', 'blue_can', 'green_can')
    GOAL_OFFSETS = {'red_can': (0.0, -0.3, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.3, 0.0)}
