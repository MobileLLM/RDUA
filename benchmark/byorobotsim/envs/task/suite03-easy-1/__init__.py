"""Six rigid-pad contact tasks for workspace 03_counter_wiping."""

from __future__ import annotations

from .wipe_whole_surface import WipeWholeSurfaceTask
from .wipe_red_spot import WipeRedSpotTask
from .wipe_upper_half import WipeUpperHalfTask
from .wipe_in_order import WipeInOrderTask
from .wipe_all_red import WipeAllRedTask
from .wipe_around import WipeAroundTask

TASK_TYPES = (WipeWholeSurfaceTask, WipeRedSpotTask, WipeUpperHalfTask,
              WipeInOrderTask, WipeAllRedTask, WipeAroundTask)
