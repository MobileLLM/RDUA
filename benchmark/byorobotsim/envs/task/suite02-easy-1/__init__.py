"""Five metal-cube transfers in the assembly-line workspace."""

from __future__ import annotations

from .move_box_left_to_machine import MoveBoxLeftToMachineTask
from .move_box_left_to_right import MoveBoxLeftToRightTask
from .move_box_machine_to_left import MoveBoxMachineToLeftTask
from .move_box_machine_to_right import MoveBoxMachineToRightTask
from .move_box_right_to_machine import MoveBoxRightToMachineTask

__all__ = [
    "MoveBoxLeftToMachineTask", "MoveBoxRightToMachineTask",
    "MoveBoxMachineToRightTask", "MoveBoxMachineToLeftTask",
    "MoveBoxLeftToRightTask",
]

TASK_TYPES = tuple(globals()[name] for name in __all__)
