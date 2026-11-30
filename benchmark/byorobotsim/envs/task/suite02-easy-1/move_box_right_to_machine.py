"""Transfer the metal cube from the right conveyor to the machine platform."""

from __future__ import annotations

from ._transfer_task import BoxTransferTask


class MoveBoxRightToMachineTask(BoxTransferTask):
    """Evaluate containment on the machine platform after a right-conveyor reset."""

    TASK_ID = "move_box_right_to_machine"
