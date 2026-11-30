"""Press the green and yellow buttons in the right rack, then close its door fully."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class PressButtonsRightCloseTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'press_buttons_right_close'
    ENTITY_ID = 'right_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('green_button_press', 'amber_button_press')
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = True
