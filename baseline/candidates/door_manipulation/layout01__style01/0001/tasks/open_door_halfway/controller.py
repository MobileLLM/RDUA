"""Observation-only planar door policy for the supplied layout01/style01 hardware.

Geometry constants are derived offline from robot.yaml, mount.yaml, and the
public style01 door asset. No simulator imports, file reads, or reset hooks.
"""

from __future__ import annotations

import math

import numpy as np

from controller.base import BaseController


class Controller(BaseController):
    """Track the observed task target using planar inverse kinematics."""

    TASK_ID = "open_door_halfway"
    TASK_TARGETS = {"open_door": 100.0, "close_door": 0.0, "open_door_halfway": 50.0}
    ARM_LENGTH = 0.344
    OPEN_ANGLE = 1.570796327
    SPEED_RAD_SEC = 0.15

    def __init__(self, context):
        super().__init__(context)
        task_id = self.context["task_id"]
        if task_id not in self.TASK_TARGETS or self.TASK_ID not in (None, task_id):
            raise ValueError(f"Unsupported task for this controller: {task_id}")
        self.timestep = float(self.context["control_timestep"])
        self.target_percent = self.TASK_TARGETS[task_id]

    @classmethod
    def reference(cls, angle):
        """Solve the outward elbow branch of the two equal-length links.

        Wrist relative to the shoulder is a circle about the door hinge.
        The fixed offset and rotated radius include the secondary mount offset.
        The passive door joint is constrained by the mount, never commanded.
        """
        cosine, sine = math.cos(angle), math.sin(angle)
        dx = 0.1785230074867909 + 0.32 * cosine - 0.1449793957 * sine
        dy = 0.2460672924753480 - 0.1449793957 * cosine - 0.32 * sine
        elbow_cosine = (dx * dx + dy * dy) / (2.0 * cls.ARM_LENGTH ** 2) - 1.0
        if not -1.000001 <= elbow_cosine <= 1.000001:
            raise ValueError(f"Unreachable reference door angle: {angle}")
        elbow = math.acos(max(-1.0, min(1.0, elbow_cosine)))
        shoulder = math.atan2(dy, dx) - elbow / 2.0
        return {"wall_joint": shoulder, "elbow_joint": elbow}

    def control(self, obs):
        """Move a bounded distance toward the target reported in observations."""
        task_obs = obs["privileged_obs"]
        current = float(np.asarray(task_obs["door_open_percent"]).item())
        target = float(np.asarray(task_obs["door_target_percent"]).item())
        if not math.isfinite(current) or not math.isfinite(target):
            raise ValueError("Door observations must be finite")
        if not math.isclose(target, self.target_percent, abs_tol=1e-5):
            raise ValueError("Observed door target does not match the selected task")
        angle = float(np.clip(current, 0.0, 100.0)) * self.OPEN_ANGLE / 100.0
        goal = target * self.OPEN_ANGLE / 100.0
        advance = float(np.clip(goal - angle, -self.SPEED_RAD_SEC * self.timestep,
                                self.SPEED_RAD_SEC * self.timestep))
        return self.joint_targets_to_action(self.reference(angle + advance))
