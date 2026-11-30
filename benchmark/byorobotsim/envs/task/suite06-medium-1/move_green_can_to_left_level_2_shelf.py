"""Move the green can from left shelf level 3 to left shelf level 2."""

from __future__ import annotations

from ._can_task import CanTransferTask


class MoveGreenCanToLeftLevel2ShelfTask(CanTransferTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_green_can_to_left_level_2_shelf'
    ADAPT_CORNERS = False
    OBJECT_ID = 'green_can'
