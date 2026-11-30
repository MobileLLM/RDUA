"""Close the initially open left rack door."""

from __future__ import annotations

from ._rack_task import RackTask


class CloseLeftRackTask(RackTask):
    """Require the left door to be within two degrees of fully closed."""

    TASK_ID = "close_left_rack"
    ENTITY_ID = "left_rack"
    GOAL = "close"
