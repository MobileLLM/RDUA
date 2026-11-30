"""Open the top drawer."""

from __future__ import annotations

from ._drawer_task import DrawerTask


class OpenTopDrawerTask(DrawerTask):
    """All drawers start closed; open drawer 5 to at least 90% of its travel."""

    TASK_ID = "open_top_drawer"
    JOINT_ID = "drawer05_slide"
    GOAL = "open"
