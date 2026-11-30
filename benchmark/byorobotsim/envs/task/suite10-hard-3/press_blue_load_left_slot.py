"""Ordered task definition for press_blue_load_left_slot."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressBlueLoadLeftSlotTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_blue_load_left_slot'
    CUES = (('cap', 'blue'),)
    STAGES = (('open', 'left'), ('seat', 'left', 'cassette', 'either'), ('close', 'left'))
