"""Close the bottom drawer."""

from __future__ import annotations

from ._drawer_task import DrawerTask


class CloseBottomDrawerTask(DrawerTask):
    """Close only the selected physical drawer within 10 mm of its lower limit."""

    TASK_ID = 'close_bottom_drawer'
    JOINT_ID = 'drawer01_slide'
    GOAL = 'close'
