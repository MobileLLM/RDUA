"""Close the workspace door from its fully open reset pose."""

from __future__ import annotations

from ._door_task import DoorTask


class CloseDoorTask(DoorTask):
    """Succeed when the door reaches its fully closed endpoint within tolerance."""

    TASK_ID = "close_door"
    TARGET_PERCENT = 0.0
