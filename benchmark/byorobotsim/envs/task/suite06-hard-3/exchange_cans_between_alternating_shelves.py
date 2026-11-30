"""Transfer each can to the opposite rack and rotate its shelf level: red to right 2, blue to left 3, green to right 1."""

from __future__ import annotations

from ..suite06_medium_1._goals_task import ShelfGoalsTask


class ExchangeCansBetweenAlternatingShelvesTask(ShelfGoalsTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'exchange_cans_between_alternating_shelves'
    GOAL_OFFSETS = {'red_can': (0.0, 0.0, 0.0), 'blue_can': (0.0, 0.0, 0.0), 'green_can': (0.0, 0.0, 0.0)}
