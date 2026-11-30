"""Sort red, blue, and green onto right levels 1, 2, and 3 after collecting them from all left levels."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class SortCansOnOppositeRackTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'sort_cans_on_opposite_rack'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
