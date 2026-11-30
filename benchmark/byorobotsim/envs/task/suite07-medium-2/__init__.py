"""Open incubator labware transfers."""

from __future__ import annotations

from .move_glass_s2_to_tray import MoveGlassS2ToTrayTask
from .move_glass_tray_to_s1 import MoveGlassTrayToS1Task
from .move_tube_r2_to_s1 import MoveTubeR2ToS1Task
from .move_tube_r2_to_r6 import MoveTubeR2ToR6Task
from .move_tube_s1_to_r1 import MoveTubeS1ToR1Task
from .move_tube_s2_to_r3 import MoveTubeS2ToR3Task

TASK_TYPES = (
    MoveGlassS2ToTrayTask,
    MoveGlassTrayToS1Task,
    MoveTubeR2ToS1Task,
    MoveTubeS1ToR1Task,
    MoveTubeS2ToR3Task,
    MoveTubeR2ToR6Task,
)

__all__ = [task.__name__ for task in TASK_TYPES]
