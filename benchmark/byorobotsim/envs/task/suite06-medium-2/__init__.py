"""Shelf tasks confined to the suite’s declared interaction scope."""

from __future__ import annotations

from .move_red_can_to_right_level_2_shelf import MoveRedCanToRightLevel2ShelfTask
from .move_blue_can_to_left_level_2_shelf import MoveBlueCanToLeftLevel2ShelfTask
from .swap_cans_across_level_2_shelves import SwapCansAcrossLevel2ShelvesTask
from .arrange_cans_on_right_level_2_shelf import ArrangeCansOnRightLevel2ShelfTask
from .put_green_can_between_red_and_blue import PutGreenCanBetweenRedAndBlueTask

TASK_TYPES = (
    MoveRedCanToRightLevel2ShelfTask,
    MoveBlueCanToLeftLevel2ShelfTask,
    SwapCansAcrossLevel2ShelvesTask,
    ArrangeCansOnRightLevel2ShelfTask,
    PutGreenCanBetweenRedAndBlueTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
