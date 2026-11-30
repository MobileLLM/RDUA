"""Ordered task definition for press_red_load_right_slot."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressRedLoadRightSlotTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_red_load_right_slot'
    CUES = (('cap', 'red'),)
    STAGES = (('open', 'right'), ('seat', 'right', 'cassette', 'either'), ('close', 'right'))
