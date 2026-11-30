"""Wipe the red spot on the slanted surface."""

from __future__ import annotations

from ._wiping_task import WipingTask


class WipeRedSpotTask(WipingTask):
    """Wipe the red spot on the slanted surface."""

    TASK_ID = "wipe_red_spot"
    COLOR = 'red'
