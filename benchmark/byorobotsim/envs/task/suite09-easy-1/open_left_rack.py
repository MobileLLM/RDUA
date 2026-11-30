"""Open the left rack door to at least 60 degrees."""

from __future__ import annotations

from ._rack_task import RackTask


class OpenLeftRackTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'open_left_rack'
    ENTITY_ID = 'left_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ()
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = False
