"""Press and release blue button, then close the right slot door."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class CloseRightSlotDoorTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'close_right_slot_door'
    CUES = (('cap', 'blue'),)
    STAGES = (('close', 'right'),)
