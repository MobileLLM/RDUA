"""Wipe every red spot while avoiding all blue spots."""

from __future__ import annotations

from ._multi_spot_task import MultiSpotWipingTask


class WipeAllRedTask(MultiSpotWipingTask):
    """Clear three red spots in any order and fail on any blue-spot contact."""

    TASK_ID = "wipe_all_red"
    SPOT_COLORS = ("red", "blue", "red", "blue", "red")
