"""Drawer operations and cycles."""

from __future__ import annotations

from .close_bottom_drawer import CloseBottomDrawerTask
from .close_open_middle_drawer import CloseOpenMiddleDrawerTask
from .open_bottom_drawer import OpenBottomDrawerTask
from .open_close_second_from_top_drawer import OpenCloseSecondFromTopDrawerTask
from .open_top_drawer import OpenTopDrawerTask

TASK_TYPES = (
    CloseBottomDrawerTask,
    CloseOpenMiddleDrawerTask,
    OpenBottomDrawerTask,
    OpenCloseSecondFromTopDrawerTask,
    OpenTopDrawerTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
