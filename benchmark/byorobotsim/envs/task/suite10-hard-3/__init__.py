"""Ordered two-chamber task suite."""

from __future__ import annotations

from .place_cassette_blue_up import PlaceCassetteBlueUpTask
from .load_both_cassette_slots import LoadBothCassetteSlotsTask
from .press_red_load_right_slot import PressRedLoadRightSlotTask
from .press_blue_load_left_slot import PressBlueLoadLeftSlotTask
from .press_cable_load_right_blue_up import PressCableLoadRightBlueUpTask

TASK_TYPES = (
    PlaceCassetteBlueUpTask, LoadBothCassetteSlotsTask,
    PressRedLoadRightSlotTask, PressBlueLoadLeftSlotTask,
    PressCableLoadRightBlueUpTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
