"""Press the green button in the right rack."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class PressGreenRightTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'press_green_right'
    ENTITY_ID = 'right_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('green_button_press',)
    REQUIRE_SWITCH = False
    CLOSE_AFTER_CONTROLS = False
