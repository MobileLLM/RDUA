"""Open the bottom drawer, then put the green battery into its rear right slot."""

from __future__ import annotations

from ..suite08_easy_1._sequence_task import MachineSequenceTask


class OpenBottomDrawerLoadGreenTask(MachineSequenceTask):
    """Complete each drawer and transfer stage in order; final batteries must be supported, upright, stable, and released."""

    TASK_ID = 'open_bottom_drawer_load_green'
    JOINT_ID = 'drawer01_slide'
    STAGES = ('open', 'place')
    GOALS = (('green_battery', 'target_surface'),)
