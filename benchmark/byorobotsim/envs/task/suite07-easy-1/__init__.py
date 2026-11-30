"""Incubator door operations."""

from __future__ import annotations

from .close_incubator import CloseIncubatorTask
from .open_incubator import OpenIncubatorTask

TASK_TYPES = (
    CloseIncubatorTask,
    OpenIncubatorTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
