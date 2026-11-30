"""Pull a single randomly positioned chair to the rightmost floor circle."""

from __future__ import annotations

from ._chair_task import ChairTask


class PullChairToRightmostCircleTask(ChairTask):
    """The rightmost target is the maroon circle, regardless of the black seat color."""

    TASK_ID = "pull_chair_to_rightmost_circle"
    GOALS = (("black_chair", "maroon"),)
