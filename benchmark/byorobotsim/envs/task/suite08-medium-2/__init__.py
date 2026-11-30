"""Open drawer battery handling."""

from __future__ import annotations

from .move_blue_battery_to_middle_rack import MoveBlueBatteryToMiddleRackTask
from .move_green_battery_to_bottom_drawer import MoveGreenBatteryToBottomDrawerTask
from .move_red_battery_to_bottom_rack import MoveRedBatteryToBottomRackTask
from .push_red_battery import PushRedBatteryTask
from .switch_red_green_battery import SwitchRedGreenBatteryTask

TASK_TYPES = (
    MoveBlueBatteryToMiddleRackTask,
    MoveGreenBatteryToBottomDrawerTask,
    MoveRedBatteryToBottomRackTask,
    PushRedBatteryTask,
    SwitchRedGreenBatteryTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
