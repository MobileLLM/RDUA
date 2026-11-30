"""Close the incubator door."""

from __future__ import annotations

from ._door_task import IncubatorDoorTask


class CloseIncubatorTask(IncubatorDoorTask):
    """Start at 90 degrees; close to within 2 degrees of zero."""

    TASK_ID = "close_incubator"
    GOAL = "close"
