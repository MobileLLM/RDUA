"""Ordered task definition for press_cable_load_right_blue_up."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressCableLoadRightBlueUpTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_cable_load_right_blue_up'
    CUES = (('cable', 'red'), ('cable', 'black'))
    STAGES = (('open', 'right'), ('seat', 'right', 'cassette', 'blue_up'), ('close', 'right'))
