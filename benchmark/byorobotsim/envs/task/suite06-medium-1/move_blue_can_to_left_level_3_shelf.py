"""Move the blue can from left shelf level 1 to left shelf level 3."""

from __future__ import annotations

from ._can_task import CanTransferTask


class MoveBlueCanToLeftLevel3ShelfTask(CanTransferTask):
    """Evaluate the authored shelf destinations with physical placement checks."""

    TASK_ID = 'move_blue_can_to_left_level_3_shelf'
    ADAPT_CORNERS = False
    OBJECT_ID = 'blue_can'
