"""Transfer the metal cube from the left conveyor to the machine platform."""

from __future__ import annotations

from ._transfer_task import BoxTransferTask


class MoveBoxLeftToMachineTask(BoxTransferTask):
    """Evaluate containment on the machine platform after a left-conveyor reset."""

    TASK_ID = "move_box_left_to_machine"
