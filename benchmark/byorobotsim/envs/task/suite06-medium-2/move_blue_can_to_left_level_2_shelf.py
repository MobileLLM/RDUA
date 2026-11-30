"""Move the blue can from right shelf level 2 to left shelf level 2."""

from __future__ import annotations

from ..suite06_medium_1._can_task import CanTransferTask


class MoveBlueCanToLeftLevel2ShelfTask(CanTransferTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_blue_can_to_left_level_2_shelf'
    ADAPT_CORNERS = False
    OBJECT_ID = 'blue_can'
