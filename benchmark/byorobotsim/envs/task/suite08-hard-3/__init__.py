"""Ordered machine tending workflows."""

from __future__ import annotations

from .load_blue_middle_drawer_close import LoadBlueMiddleDrawerCloseTask
from .open_bottom_drawer_load_black_close import OpenBottomDrawerLoadBlackCloseTask
from .open_bottom_drawer_load_green import OpenBottomDrawerLoadGreenTask
from .open_second_drawer_swap_close import OpenSecondDrawerSwapCloseTask
from .open_top_drawer_unload_red_close import OpenTopDrawerUnloadRedCloseTask

TASK_TYPES = (
    LoadBlueMiddleDrawerCloseTask,
    OpenBottomDrawerLoadBlackCloseTask,
    OpenBottomDrawerLoadGreenTask,
    OpenSecondDrawerSwapCloseTask,
    OpenTopDrawerUnloadRedCloseTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
