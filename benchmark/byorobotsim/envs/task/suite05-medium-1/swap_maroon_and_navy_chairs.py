"""Swap maroon on the black circle with navy on the navy circle."""

from __future__ import annotations

from ._chair_task import ChairTask


class SwapMaroonAndNavyChairsTask(ChairTask):
    """Require maroon at navy's original circle and navy at maroon's original circle."""

    TASK_ID = "swap_maroon_and_navy_chairs"
    GOALS = (("maroon_chair", "navy"), ("navy_chair", "black"))
