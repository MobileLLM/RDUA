"""Press and release black button, then open the left slot door, then close the left slot door."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class PressBlackCycleLeftSlotTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'press_black_cycle_left_slot'
    CUES = (('cap', 'black'),)
    STAGES = (('open', 'left'), ('close', 'left'))
