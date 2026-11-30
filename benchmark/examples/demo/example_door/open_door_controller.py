"""Grasp the door handle and follow its hinge arc with a planar modular arm.

Copied from the saved modular suite01-easy-1 layout01/style01 candidate.
"""

from __future__ import annotations

import math
from collections.abc import Iterator, Mapping
from typing import Any

import numpy as np

from byorobotsim.controller.motion import MotionController
from byorobotsim.controller.backends.mujoco.planner import MujocoPlanner
from byorobotsim.controller.commands import Feedback, MotionCommand


class DoorController(MotionController):
    """Control one three-joint modular arm using observed hinge feedback."""

    TASK_ID = "open_door"
    planning_backend = "mujoco"
    requires_privileged_obs = True

    def __init__(self, context: Mapping[str, Any]) -> None:
        """Configure the independent planning model and measure the copied arm geometry."""
        super().__init__(context, MujocoPlanner(context))
        self.joints = tuple(joint for spec in context["actions"].values()
                            for joint in spec["joint_target_ranges"])
        self.planner.configure(self.joints, "hand__tool0")
        self.planner.bind_state("workspace/object/door/door_hinge", "door_joint_state")
        self.feedback = Feedback(integral_gain=0.15, integral_limit=0.04, velocity_feedforward=True)
        positions = context["planning"]["zero_link_positions"]
        self.link_length = float(positions["j2__root"][0] - positions["j1__root"][0])
        self.tool_offset = float(positions["hand__tool0"][0] - positions["j3__root"][0])
        self.planner.forward_kinematics(dict.fromkeys(self.joints, 0.0))
        self.base = self.planner.scratch.xpos[self.planner.model.body("robot/j1__root").id].copy()

    def pose(self, angle: float, normal_offset: float = 0.0) -> dict[str, float]:
        """Solve the planar arm with the elbow branch in front of the doorway."""
        yaw = math.pi / 2 - angle
        normal = np.array([math.sin(angle), math.cos(angle)])
        handle = np.array([
            -0.45 + 0.8 * math.cos(angle) - 0.06 * math.sin(angle),
            -0.03 - 0.8 * math.sin(angle) - 0.06 * math.cos(angle),
        ])
        point = handle + normal * normal_offset
        wrist = point - self.tool_offset * normal
        displacement = wrist - self.base[:2]
        cosine = np.clip((np.dot(displacement, displacement) - 2 * self.link_length**2)
                         / (2 * self.link_length**2), -1, 1)
        elbow = math.acos(cosine)
        shoulder = math.atan2(displacement[1], displacement[0]) - elbow / 2
        return {"j1": shoulder, "j2": -elbow, "j3": yaw - shoulder - elbow}

    def angle(self) -> float:
        """Read the hinge angle reconstructed from the latest task observation."""
        joint = self.planner.model.joint("workspace/object/door/door_hinge")
        return float(self.planner.measured.qpos[joint.qposadr[0]])

    def program(self) -> Iterator[MotionCommand]:
        """Approach with open fingers, grasp the handle, and pull along the hinge arc."""
        angle = self.angle()
        yield self.open("hand", seconds=0.3)
        yield self.move_joints(self.pose(angle, -0.15), seconds=3)
        yield self.move_joints(self.pose(angle, 0.04), seconds=1.5)
        yield self.close("hand", seconds=1.5)
        goal = self.angle()
        for _ in range(1100):
            angle = self.angle()
            goal = min(math.pi / 2, goal + 0.003, angle + 0.025)
            yield self.track(self.pose(goal, 0.04), grippers={"hand": 1.0}, feedback=self.feedback)
        yield self.hold(10)
