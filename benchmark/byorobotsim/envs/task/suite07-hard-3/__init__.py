"""Ordered laboratory workflows."""

from __future__ import annotations

from .move_tube_r1_via_r5_to_r6 import MoveTubeR1ViaR5ToR6Task
from .open_incubator_move_glass_to_tray import OpenIncubatorMoveGlassToTrayTask
from .open_load_glass_close_incubator import OpenLoadGlassCloseIncubatorTask
from .open_unload_tube_r4_close_incubator import OpenUnloadTubeR4CloseIncubatorTask
from .put_tube_r4_in_incubator_close import PutTubeR4InIncubatorCloseTask

TASK_TYPES = (
    MoveTubeR1ViaR5ToR6Task,
    OpenIncubatorMoveGlassToTrayTask,
    OpenLoadGlassCloseIncubatorTask,
    OpenUnloadTubeR4CloseIncubatorTask,
    PutTubeR4InIncubatorCloseTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
