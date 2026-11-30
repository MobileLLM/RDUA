"""Put the blue battery into the open middle drawer, then close it."""

from __future__ import annotations

from ..suite08_easy_1._sequence_task import MachineSequenceTask


class LoadBlueMiddleDrawerCloseTask(MachineSequenceTask):
    """Complete each drawer and transfer stage in order; final batteries must be supported, upright, stable, and released."""

    TASK_ID = 'load_blue_middle_drawer_close'
    JOINT_ID = 'drawer03_slide'
    STAGES = ('place', 'close')
    GOALS = (('blue_battery', 'target_surface'),)
