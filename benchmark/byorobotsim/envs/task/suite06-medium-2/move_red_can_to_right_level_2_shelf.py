"""Move the red can from left shelf level 2 to right shelf level 2."""

from __future__ import annotations

from ..suite06_medium_1._can_task import CanTransferTask


class MoveRedCanToRightLevel2ShelfTask(CanTransferTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_red_can_to_right_level_2_shelf'
    ADAPT_CORNERS = False
    OBJECT_ID = 'red_can'
