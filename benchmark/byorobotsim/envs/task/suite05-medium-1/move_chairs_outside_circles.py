"""Move all three chairs fully outside every painted circle."""

from __future__ import annotations

from ._chair_task import ChairTask


class MoveChairsOutsideCirclesTask(ChairTask):
    """Start at matching colors and require every chair outside all circles by 20 mm."""

    TASK_ID = "move_chairs_outside_circles"
    OUTSIDE = True
