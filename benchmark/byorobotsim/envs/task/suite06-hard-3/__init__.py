"""Shelf tasks confined to the suite’s declared interaction scope."""

from __future__ import annotations

from .move_blue_can_to_right_level_1_shelf import MoveBlueCanToRightLevel1ShelfTask
from .swap_red_and_blue_cans import SwapRedAndBlueCansTask
from .move_all_cans_to_red_rack import MoveAllCansToRedRackTask
from .distribute_cans_across_both_racks import DistributeCansAcrossBothRacksTask
from .reverse_cans_across_rack_levels import ReverseCansAcrossRackLevelsTask
from .sort_cans_on_opposite_rack import SortCansOnOppositeRackTask
from .exchange_cans_between_alternating_shelves import ExchangeCansBetweenAlternatingShelvesTask

TASK_TYPES = (
    MoveBlueCanToRightLevel1ShelfTask,
    SwapRedAndBlueCansTask,
    MoveAllCansToRedRackTask,
    DistributeCansAcrossBothRacksTask,
    ReverseCansAcrossRackLevelsTask,
    SortCansOnOppositeRackTask,
    ExchangeCansBetweenAlternatingShelvesTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
