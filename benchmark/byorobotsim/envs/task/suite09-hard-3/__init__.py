"""Server rack task suite."""

from __future__ import annotations

from .press_buttons_right_close import PressButtonsRightCloseTask
from .press_green_left_close import PressGreenLeftCloseTask
from .open_left_controls_close import OpenLeftControlsCloseTask
from .open_right_switch_close import OpenRightSwitchCloseTask
from .open_right_yellow_close import OpenRightYellowCloseTask

TASK_TYPES = (
    PressButtonsRightCloseTask, PressGreenLeftCloseTask,
    OpenLeftControlsCloseTask, OpenRightSwitchCloseTask,
    OpenRightYellowCloseTask,
)

__all__ = [task.__name__ for task in TASK_TYPES]
