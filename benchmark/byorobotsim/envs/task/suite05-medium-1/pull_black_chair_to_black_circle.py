"""Move the black chair from the maroon circle to the black circle."""

from __future__ import annotations

from ._chair_task import ChairTask


class PullBlackChairToBlackCircleTask(ChairTask):
    """Spawn only the black chair at the wrong colored target."""

    TASK_ID = "pull_black_chair_to_black_circle"
    GOALS = (("black_chair", "black"),)
