"""Observation-only controller API; no simulator objects cross this boundary."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping
from copy import deepcopy
from typing import Any, Self

import numpy as np


class BaseController(ABC):
    """Construct once per episode with public metadata, then consume observations.

    Context contains task identity, timing, joint IDs, action specifications,
    and optional static geometry for an independent kinematic planning model.
    It must not contain an environment, runtime, callbacks, or evaluator objects.
    Policies may keep internal state, but all changing world state comes from obs.
    This interface is a programming contract, not a Python security sandbox.
    """

    TASK_ID: str | None = None
    requires_privileged_obs = False
    planning_backend: str | None = None

    def __init__(self, context: Mapping[str, Any]) -> None:
        """Copy episode metadata without retaining any live simulation objects."""
        self.context = deepcopy(dict(context))
        if self.TASK_ID is not None and self.context["task_id"] != self.TASK_ID:
            raise ValueError(f"{type(self).__name__} requires task {self.TASK_ID}")

    @classmethod
    def from_environment(cls, env: Any) -> Self:
        """Construct from static environment metadata without retaining live handles."""
        if cls.requires_privileged_obs and not env.gym_config.allow_privileged_obs:
            raise ValueError(f"{cls.__name__} requires allow_privileged_obs=True")
        actions = {}
        for robot_id, space in env.action_space.spaces.items():
            ids = env.action_ids_by_robot[robot_id]
            actions[robot_id] = {
                "ids": list(ids),
                "low": space.low.tolist(),
                "high": space.high.tolist(),
                "dtype": space.dtype.name,
                "joint_target_ranges": {
                    joint: list(env.target_range(joint))
                    for joint in ids
                    if joint not in env.robot.gripper_controls
                },
            }
        context = {
            "task_id": getattr(env, "TASK_ID", None),
            "control_timestep": env.control_timestep,
            "joint_ids": list(env.joint_ids),
            "actions": actions,
            "joint_action_space": env.gym_config.joint_action_space,
        }
        if cls.planning_backend is not None:
            if cls.planning_backend != "mujoco":
                raise ValueError(f"Unknown planning backend: {cls.planning_backend}")
            from .backends.mujoco import planning_metadata

            context["planning"] = planning_metadata(env)
        context.update(cls.context_metadata(env))
        return cls(context)

    @staticmethod
    def context_metadata(env: Any) -> dict[str, Any]:
        """Allow a task controller to copy its own static task metadata at setup."""
        return {}

    @abstractmethod
    def control(self, obs: Mapping[str, Any]) -> Mapping[str, np.ndarray]:
        """Compute bounded action vectors, keyed by robot ID, from observations."""
        raise NotImplementedError

    def joint_targets_to_action(
        self, targets: Mapping[str, float], *, grippers: Mapping[str, float] | None = None
    ) -> dict[str, np.ndarray]:
        """Convert physical joint targets to normalized absolute-joint actions.

        Targets use the IDs in context['actions'], in radians for angular joints
        and metres for linear joints. Clip to the declared physical limits before
        normalizing. Logical grippers use explicit closure fractions in [0, 1].
        This conversion supports absolute_joint environments only.
        """
        if self.context.get("joint_action_space", "absolute_joint") != "absolute_joint":
            raise ValueError("Physical target conversion requires absolute_joint actions")
        result = {}
        for robot_id, spec in self.context["actions"].items():
            values = []
            for index, joint_id in enumerate(spec["ids"]):
                if joint_id in spec["joint_target_ranges"]:
                    lower, upper = spec["joint_target_ranges"][joint_id]
                    target = float(targets[joint_id])
                    if not np.isfinite(target) or not np.isfinite([lower, upper]).all() or upper <= lower:
                        raise ValueError(f"Invalid target or physical range for {joint_id}")
                    fraction = (np.clip(target, lower, upper) - lower) / (upper - lower)
                else:
                    if grippers is None or joint_id not in grippers:
                        raise ValueError(f"{joint_id} requires an explicit gripper closure fraction")
                    fraction = float(grippers[joint_id])
                    if not np.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
                        raise ValueError(f"Invalid gripper closure for {joint_id}: {fraction}")
                values.append(spec["low"][index] + fraction * (spec["high"][index] - spec["low"][index]))
            result[robot_id] = np.asarray(values, dtype=spec["dtype"])
        return result
