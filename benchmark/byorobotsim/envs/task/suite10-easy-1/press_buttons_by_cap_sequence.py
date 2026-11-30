"""Task definition for press buttons by cap sequence."""

from __future__ import annotations

from ._button_task import ButtonTask


class PressButtonsByCapSequenceTask(ButtonTask):
    """Press and release the blue, red, and black caps in that order."""

    TASK_ID = "press_buttons_by_cap_sequence"
    CUES = (('cap', 'blue'), ('cap', 'red'), ('cap', 'black'))
