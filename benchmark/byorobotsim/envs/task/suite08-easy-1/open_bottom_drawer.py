"""Open the bottom drawer."""

from __future__ import annotations

from ._drawer_task import DrawerTask


class OpenBottomDrawerTask(DrawerTask):
    """Open drawer 1 to at least 90 percent of its physical travel."""

    TASK_ID = "open_bottom_drawer"
    JOINT_ID = "drawer01_slide"
    GOAL = "open"
