"""Shelf tasks confined to the suite’s declared interaction scope."""

from __future__ import annotations

from .move_red_can_to_left_level_1_shelf import MoveRedCanToLeftLevel1ShelfTask
from .move_green_can_to_left_level_2_shelf import MoveGreenCanToLeftLevel2ShelfTask
from .move_blue_can_to_left_level_3_shelf import MoveBlueCanToLeftLevel3ShelfTask
from .gather_cans_on_left_level_2_shelf import GatherCansOnLeftLevel2ShelfTask
from .sort_cans_across_left_shelf_levels import SortCansAcrossLeftShelfLevelsTask

TASK_TYPES = (
    MoveRedCanToLeftLevel1ShelfTask,
    MoveGreenCanToLeftLevel2ShelfTask,
    MoveBlueCanToLeftLevel3ShelfTask,
    GatherCansOnLeftLevel2ShelfTask,
    SortCansAcrossLeftShelfLevelsTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
