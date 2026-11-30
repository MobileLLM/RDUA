"""Close the right rack door fully."""

from __future__ import annotations

from ._rack_task import RackTask


class CloseRightRackTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'close_right_rack'
    ENTITY_ID = 'right_rack'
    GOAL = 'close'
    REQUIRED_BUTTONS = ()
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = False
