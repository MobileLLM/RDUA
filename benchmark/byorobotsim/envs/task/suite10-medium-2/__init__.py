"""Ordered two-chamber task suite."""

from __future__ import annotations

from .open_left_slot_door import OpenLeftSlotDoorTask
from .close_right_slot_door import CloseRightSlotDoorTask
from .press_cap_sequence_open_both import PressCapSequenceOpenBothTask
from .press_buttons_by_cable_sequence import PressButtonsByCableSequenceTask
from .press_black_cycle_left_slot import PressBlackCycleLeftSlotTask

TASK_TYPES = (
    OpenLeftSlotDoorTask, CloseRightSlotDoorTask,
    PressCapSequenceOpenBothTask, PressButtonsByCableSequenceTask,
    PressBlackCycleLeftSlotTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
