"""Move the green battery from the rack into the empty slot in the bottom drawer."""

from __future__ import annotations

from ..suite08_easy_1._battery_task import BatteryTask


class MoveGreenBatteryToBottomDrawerTask(BatteryTask):
    """Red, green, and blue rack batteries receive seeded random levels and positions at reset. Three bottom-drawer slots contain red, blue, and black batteries; only r02_c02 is empty."""

    TASK_ID = "move_green_battery_to_bottom_drawer"
    GOALS = (("green_battery", "target_surface"),)
    RANDOMIZE_RACK = True
    PRESERVE_IDS = ("red_drawer_battery", "blue_drawer_battery", "black_drawer_battery")
