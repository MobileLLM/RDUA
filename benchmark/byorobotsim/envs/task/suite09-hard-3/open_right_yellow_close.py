"""Open the right rack door, then press its yellow button, then close its door fully."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class OpenRightYellowCloseTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'open_right_yellow_close'
    ENTITY_ID = 'right_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('amber_button_press',)
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = True
