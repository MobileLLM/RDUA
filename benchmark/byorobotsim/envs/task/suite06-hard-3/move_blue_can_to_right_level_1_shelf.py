"""Move blue to right level 1, green to right level 2, and red to right level 3."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class MoveBlueCanToRightLevel1ShelfTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_blue_can_to_right_level_1_shelf'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
