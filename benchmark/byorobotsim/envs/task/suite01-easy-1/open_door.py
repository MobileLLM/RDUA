"""Open the workspace door from its fully closed reset pose."""

from __future__ import annotations

from ._door_task import DoorTask


class OpenDoorTask(DoorTask):
    """Succeed when the door reaches its fully open endpoint within tolerance."""

    TASK_ID = "open_door"
    TARGET_PERCENT = 100.0
