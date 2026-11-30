"""Move the red can from left shelf level 3 to left shelf level 1."""

from __future__ import annotations

from ._can_task import CanTransferTask


class MoveRedCanToLeftLevel1ShelfTask(CanTransferTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_red_can_to_left_level_1_shelf'
    ADAPT_CORNERS = False
    OBJECT_ID = 'red_can'
