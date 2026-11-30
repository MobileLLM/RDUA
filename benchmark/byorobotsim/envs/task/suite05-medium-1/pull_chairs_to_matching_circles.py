"""Pull three nearby chairs into the floor circles matching their seat colors."""

from __future__ import annotations

from ._chair_task import ChairTask


class PullChairsToMatchingCirclesTask(ChairTask):
    """Start outside the targets and require all three complete color matches."""

    TASK_ID = "pull_chairs_to_matching_circles"
    GOALS = (("black_chair", "black"), ("navy_chair", "navy"), ("maroon_chair", "maroon"))
