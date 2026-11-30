"""Open the left rack door, then press its green button, then close its door fully."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class PressGreenLeftCloseTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'press_green_left_close'
    ENTITY_ID = 'left_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('green_button_press',)
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = True
