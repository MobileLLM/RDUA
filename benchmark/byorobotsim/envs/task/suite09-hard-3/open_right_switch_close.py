"""Open the right rack door, then turn its red rocker switch ON, then close its door fully."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class OpenRightSwitchCloseTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'open_right_switch_close'
    ENTITY_ID = 'right_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ()
    REQUIRE_SWITCH = True
    CLOSE_AFTER_CONTROLS = True
