"""Seven chair placement, swap, removal, and height sorting tasks for the bar counter."""

from __future__ import annotations

from .pull_chairs_to_matching_circles import PullChairsToMatchingCirclesTask
from .pull_black_chair_to_black_circle import PullBlackChairToBlackCircleTask
from .swap_maroon_and_navy_chairs import SwapMaroonAndNavyChairsTask
from .pull_chair_to_rightmost_circle import PullChairToRightmostCircleTask
from .swap_left_and_right_chairs import SwapLeftAndRightChairsTask
from .move_chairs_outside_circles import MoveChairsOutsideCirclesTask
from .sort_chairs_by_height import SortChairsByHeightTask

TASK_TYPES = (PullChairsToMatchingCirclesTask, PullBlackChairToBlackCircleTask,
              SwapMaroonAndNavyChairsTask, PullChairToRightmostCircleTask,
              SwapLeftAndRightChairsTask, MoveChairsOutsideCirclesTask, SortChairsByHeightTask)

__all__ = [task.__name__ for task in TASK_TYPES]
