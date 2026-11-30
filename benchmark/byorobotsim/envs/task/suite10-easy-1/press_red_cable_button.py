"""Task definition for press red cable button."""

from __future__ import annotations

from ._button_task import ButtonTask


class PressRedCableButtonTask(ButtonTask):
    """The red cable terminates at the black cap; only that cap should be pressed and released."""

    TASK_ID = "press_red_cable_button"
    CUES = (('cable', 'red'),)
