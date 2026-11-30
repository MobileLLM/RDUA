"""Move the red battery from the top drawer to the bottom rack level."""

from __future__ import annotations

from ..suite08_easy_1._battery_task import BatteryTask


class MoveRedBatteryToBottomRackTask(BatteryTask):
    """All four top-drawer pockets are occupied. Transfer only red; keep the other three batteries seated."""

    TASK_ID = "move_red_battery_to_bottom_rack"
    GOALS = (("red_battery", "target_surface"),)
    PRESERVE_IDS = ("green_battery", "blue_battery", "black_battery")
