"""Transfer the metal cube from the machine platform to the right conveyor."""

from __future__ import annotations

from ._transfer_task import BoxTransferTask


class MoveBoxMachineToRightTask(BoxTransferTask):
    """Evaluate containment on the right conveyor after a machine-platform reset."""

    TASK_ID = "move_box_machine_to_right"
