"""Ordered task definition for press_cap_sequence_open_both."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressCapSequenceOpenBothTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_cap_sequence_open_both'
    CUES = (('cap', 'blue'), ('cap', 'red'), ('cap', 'black'))
    STAGES = (('open', 'left'), ('open', 'right'))
