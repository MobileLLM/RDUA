"""Open the second drawer from the bottom, swap its red battery with the green battery on rack level 2, then close the drawer."""

from __future__ import annotations

from ..suite08_easy_1._sequence_task import MachineSequenceTask


class OpenSecondDrawerSwapCloseTask(MachineSequenceTask):
    """Complete each drawer and transfer stage in order; final batteries must be supported, upright, stable, and released."""

    TASK_ID = 'open_second_drawer_swap_close'
    JOINT_ID = 'drawer02_slide'
    STAGES = ('open', 'place', 'close')
    GOALS = (('green_battery', 'drawer_target'), ('red_battery', 'rack_target'))
