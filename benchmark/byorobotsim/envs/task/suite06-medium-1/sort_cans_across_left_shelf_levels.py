"""Place red on left level 1, green on left level 2, and blue on left level 3."""

from __future__ import annotations

from ._goals_task import ShelfGoalsTask


class SortCansAcrossLeftShelfLevelsTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'sort_cans_across_left_shelf_levels'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
