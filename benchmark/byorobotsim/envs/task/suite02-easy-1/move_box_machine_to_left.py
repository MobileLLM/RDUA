"""Transfer the metal cube from the machine platform to the left conveyor."""

from __future__ import annotations

from ._transfer_task import BoxTransferTask


class MoveBoxMachineToLeftTask(BoxTransferTask):
    """Evaluate containment on the left conveyor after a machine-platform reset."""

    TASK_ID = "move_box_machine_to_left"
