"""Swap the red battery in the second drawer with the green battery on rack level 2."""

from __future__ import annotations

from ..suite08_easy_1._battery_task import BatteryTask


class SwitchRedGreenBatteryTask(BatteryTask):
    """Green must occupy red's exact original drawer pocket, while red must rest on green's original rack level 2. Both goals must hold simultaneously."""

    TASK_ID = "switch_red_green_battery"
    GOALS = (("green_battery", "drawer_target"), ("red_battery", "rack_target"))
