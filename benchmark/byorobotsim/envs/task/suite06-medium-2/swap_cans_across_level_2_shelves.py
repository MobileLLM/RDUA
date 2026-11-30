"""Exchange red and blue across the level 2 shelves while placing green in the left rear slot."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class SwapCansAcrossLevel2ShelvesTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'swap_cans_across_level_2_shelves'
    GOAL_RADII_M = {'green_can': .045}
    GOAL_OFFSETS = {'red_can': (0.0, 0.3, 0.0), 'blue_can': (0.0, -0.3, 0.0), 'green_can': (0.0, 0.3, 0.0)}
