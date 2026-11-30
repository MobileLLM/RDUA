"""Turn the red rocker switch in the right rack ON."""

from __future__ import annotations

from ..suite09_easy_1._rack_task import RackTask


class ToggleRedSwitchRightTask(RackTask):
    """Evaluate only the selected rack and its required operation history."""

    TASK_ID = 'toggle_red_switch_right'
    ENTITY_ID = 'right_rack'
    GOAL = 'open'
    REQUIRED_BUTTONS = ()
    REQUIRE_SWITCH = True
    CLOSE_AFTER_CONTROLS = False
