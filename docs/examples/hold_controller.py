"""Manual pipeline candidate: hold the reset pose without attempting to solve a task."""

from collections.abc import Iterator
from typing import Any

from byorobotsim.controller import MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from byorobotsim.controller.commands import Hold


class HoldController(MotionController):
    """Exercise the standard controller/planner contract with measured unsuccessful rollouts."""

    planning_backend = "mujoco"

    def __init__(self, context: dict[str, Any]) -> None:
        """Configure all physical joints and use the root frame for this stationary check."""
        planner = MujocoPlanner(context)
        joints = tuple(joint for spec in context["actions"].values() for joint in spec["joint_target_ranges"])
        planner.configure(joints, context["planning"]["root_link"])
        super().__init__(context, planner)

    def program(self) -> Iterator[Hold]:
        """Hold the initial targets through the full benchmark horizon."""
        yield self.hold(60)
