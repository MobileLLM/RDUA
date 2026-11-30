"""Ordered task definition for open_left_controls_close."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class OpenLeftControlsCloseTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'open_left_controls_close'
    ENTITY_ID = 'left_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('green_button_press', 'amber_button_press')
    REQUIRE_SWITCH = True
    CLOSE_AFTER_CONTROLS = True
