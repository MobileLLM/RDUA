"""Wipe red, blue, and black spots in that order."""

from __future__ import annotations

from ._multi_spot_task import MultiSpotWipingTask


class WipeInOrderTask(MultiSpotWipingTask):
    """Fail if a future color is touched before the current spot is fully cleared."""

    TASK_ID = "wipe_in_order"
    SPOT_COLORS = ("red", "blue", "black")
    ORDERED = True
