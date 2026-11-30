"""Move the blue battery from the middle drawer to rack level 3."""

from __future__ import annotations

from ..suite08_easy_1._battery_task import BatteryTask


class MoveBlueBatteryToMiddleRackTask(BatteryTask):
    """Transfer the selected battery with its source drawer already open; no drawer operation is required."""

    TASK_ID = 'move_blue_battery_to_middle_rack'
    GOALS = (('blue_battery', 'target_surface'),)
