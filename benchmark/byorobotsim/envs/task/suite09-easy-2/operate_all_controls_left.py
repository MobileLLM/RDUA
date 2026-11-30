"""Press the green and yellow buttons in the left rack and turn its red rocker switch ON."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class OperateAllControlsLeftTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'operate_all_controls_left'
    ENTITY_ID = 'left_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ('green_button_press', 'amber_button_press')
    REQUIRE_SWITCH = True
    CLOSE_AFTER_CONTROLS = False
