"""Open the initially closed right rack door."""

from __future__ import annotations

from ._rack_task import RackTask


class OpenRightRackTask(RackTask):
    """Require the right door to open to at least sixty degrees."""

    TASK_ID = "open_right_rack"
    ENTITY_ID = "right_rack"
    GOAL = "open"
