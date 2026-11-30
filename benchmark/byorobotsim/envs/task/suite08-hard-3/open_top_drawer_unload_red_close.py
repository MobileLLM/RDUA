"""Open the top drawer, move the red battery to rack level 1, then close the drawer."""

from __future__ import annotations

from ..suite08_easy_1._sequence_task import MachineSequenceTask


class OpenTopDrawerUnloadRedCloseTask(MachineSequenceTask):
    """Complete each drawer and transfer stage in order; final batteries must be supported, upright, stable, and released."""

    TASK_ID = 'open_top_drawer_unload_red_close'
    JOINT_ID = 'drawer05_slide'
    STAGES = ('open', 'place', 'close')
    GOALS = (('red_battery', 'target_surface'),)
