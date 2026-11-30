"""Server rack task suite."""

from __future__ import annotations

from .open_left_rack import OpenLeftRackTask
from .close_right_rack import CloseRightRackTask
from .close_left_rack import CloseLeftRackTask
from .open_right_rack import OpenRightRackTask

TASK_TYPES = (OpenLeftRackTask, CloseRightRackTask, CloseLeftRackTask, OpenRightRackTask)

__all__ = [task.__name__ for task in TASK_TYPES]
