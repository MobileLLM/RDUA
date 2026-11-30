"""Transfer the metal cube from the left conveyor to the right conveyor."""

from __future__ import annotations

from ._transfer_task import BoxTransferTask


class MoveBoxLeftToRightTask(BoxTransferTask):
    """Evaluate containment on the right conveyor after a left-conveyor reset."""

    TASK_ID = "move_box_left_to_right"
