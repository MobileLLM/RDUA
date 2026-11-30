"""Open the bottom drawer, put the black battery into its front left slot, then close the drawer."""

from __future__ import annotations

from ..suite08_easy_1._sequence_task import MachineSequenceTask


class OpenBottomDrawerLoadBlackCloseTask(MachineSequenceTask):
    """Complete each drawer and transfer stage in order; final batteries must be supported, upright, stable, and released."""

    TASK_ID = 'open_bottom_drawer_load_black_close'
    JOINT_ID = 'drawer01_slide'
    STAGES = ('open', 'place', 'close')
    GOALS = (('black_battery', 'target_surface'),)
