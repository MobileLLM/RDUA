"""Ordered task definition for press_buttons_by_cable_sequence."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressButtonsByCableSequenceTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_buttons_by_cable_sequence'
    CUES = (('cable', 'red'), ('cable', 'blue'), ('cable', 'black'))
    STAGES = (('close', 'left'), ('close', 'right'))
