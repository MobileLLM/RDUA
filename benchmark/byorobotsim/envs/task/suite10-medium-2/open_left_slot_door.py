"""Press and release red button, then open the left slot door."""

from __future__ import annotations

from ..suite10_easy_1._sequence_task import CellSequenceTask


class OpenLeftSlotDoorTask(CellSequenceTask):
    """Require the authored press, door, and placement history in order."""

    TASK_ID = 'open_left_slot_door'
    CUES = (('cap', 'red'),)
    STAGES = (('open', 'left'),)
