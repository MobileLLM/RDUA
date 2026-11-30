"""Sort the three stools from shortest on the left to tallest on the right."""

from __future__ import annotations

from ._chair_task import ChairTask


class SortChairsByHeightTask(ChairTask):
    """Start in a seeded unsorted permutation and sort navy, maroon, then black."""

    TASK_ID = "sort_chairs_by_height"
    GOALS = (("navy_chair", "black"), ("maroon_chair", "navy"), ("black_chair", "maroon"))
