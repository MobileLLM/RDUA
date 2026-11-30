"""Server rack task suite."""

from __future__ import annotations

from .operate_all_controls_left import OperateAllControlsLeftTask
from .press_green_right import PressGreenRightTask
from .toggle_red_switch_right import ToggleRedSwitchRightTask
from .press_yellow_then_green_left import PressYellowThenGreenLeftTask
from .toggle_red_switch_both import ToggleRedSwitchBothTask

TASK_TYPES = (OperateAllControlsLeftTask, PressGreenRightTask, ToggleRedSwitchRightTask,
              PressYellowThenGreenLeftTask, ToggleRedSwitchBothTask)

__all__ = [task.__name__ for task in TASK_TYPES]
