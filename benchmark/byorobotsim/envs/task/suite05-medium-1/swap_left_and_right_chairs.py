"""Swap the leftmost and rightmost chairs while keeping the middle chair in place."""

from __future__ import annotations

from ._chair_task import ChairTask


class SwapLeftAndRightChairsTask(ChairTask):
    """Start with three color matches; exchange black and maroon and preserve navy."""

    TASK_ID = "swap_left_and_right_chairs"
    GOALS = (("black_chair", "maroon"), ("navy_chair", "navy"), ("maroon_chair", "black"))
