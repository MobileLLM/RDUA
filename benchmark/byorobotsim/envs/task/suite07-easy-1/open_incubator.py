"""Open the incubator door to at least 60 degrees."""

from __future__ import annotations

from ._door_task import IncubatorDoorTask


class OpenIncubatorTask(IncubatorDoorTask):
    """Start fully closed."""

    TASK_ID = "open_incubator"
    GOAL = "open"
