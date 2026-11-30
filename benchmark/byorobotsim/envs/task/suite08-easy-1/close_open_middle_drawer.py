"""Close the middle drawer, then open it."""

from __future__ import annotations

from ._sequence_task import DrawerCycleTask


class CloseOpenMiddleDrawerTask(DrawerCycleTask):
    """Observe the intermediate drawer state before the final state; reset clears the stage history."""

    TASK_ID = 'close_open_middle_drawer'
    JOINT_ID = 'drawer03_slide'
    GOAL = 'open'
    STAGES = ('close', 'open')
