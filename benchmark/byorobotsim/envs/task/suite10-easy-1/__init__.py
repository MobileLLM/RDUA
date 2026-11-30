"""Five button-only two-chamber tasks."""

from __future__ import annotations

from .press_red_button import PressRedButtonTask
from .press_red_cable_button import PressRedCableButtonTask
from .press_buttons_by_cap_sequence import PressButtonsByCapSequenceTask
from .press_black_then_black_cable import PressBlackThenBlackCableTask
from .press_middle_button import PressMiddleButtonTask

TASK_TYPES = (PressRedButtonTask, PressRedCableButtonTask, PressButtonsByCapSequenceTask,
              PressBlackThenBlackCableTask, PressMiddleButtonTask)

__all__ = [task.__name__ for task in TASK_TYPES]
