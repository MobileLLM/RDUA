"""Task definition for press red button."""

from __future__ import annotations

from ._button_task import ButtonTask


class PressRedButtonTask(ButtonTask):
    """Press and release the red cap, which is connected to the blue cable."""

    TASK_ID = "press_red_button"
    CUES = (('cap', 'red'),)
