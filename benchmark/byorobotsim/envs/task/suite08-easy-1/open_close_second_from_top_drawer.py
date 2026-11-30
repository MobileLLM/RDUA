"""Open the second drawer from the top, then close it."""

from __future__ import annotations

from ._sequence_task import DrawerCycleTask


class OpenCloseSecondFromTopDrawerTask(DrawerCycleTask):
    """Observe the intermediate drawer state before the final state; reset clears the stage history."""

    TASK_ID = 'open_close_second_from_top_drawer'
    JOINT_ID = 'drawer04_slide'
    GOAL = 'close'
    STAGES = ('open', 'close')
