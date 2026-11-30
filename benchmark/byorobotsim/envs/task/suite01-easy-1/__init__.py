"""Open and close the hinged door in workspace 01_door."""

from __future__ import annotations

from .close_door import CloseDoorTask
from .open_door import OpenDoorTask

__all__ = ["CloseDoorTask", "OpenDoorTask"]

TASK_TYPES = tuple(globals()[name] for name in __all__)
