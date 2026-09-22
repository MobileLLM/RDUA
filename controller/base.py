"""Observation-only controller API; no simulator objects cross this boundary."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping
from copy import deepcopy
from typing import Any

import numpy as np


class BaseController(ABC):
    """Construct once per episode with public metadata, then consume observations.

    Context contains task identity, timing, joint IDs, and action specifications.
    It must not contain an environment, runtime, callbacks, or evaluator objects.
    Policies may keep internal state, but all changing world state comes from obs.
    This interface is a programming contract, not a Python security sandbox.
    """

    def __init__(self, context: Mapping[str, Any]) -> None:
        self.context = deepcopy(dict(context))

    @abstractmethod
    def control(self, obs: Mapping[str, Any]) -> Mapping[str, np.ndarray]:
        """Compute bounded action vectors, keyed by robot ID, from observations."""
        raise NotImplementedError

    def joint_targets_to_action(self, targets: Mapping[str, float]) -> dict[str, np.ndarray]:
        """Convert physical joint targets to normalized absolute-joint actions.

        Targets use the IDs in context['actions'], in radians for angular joints
        and metres for linear joints. Clip to the declared physical limits before
        normalizing. Logical grippers require policy-specific normalized actions;
        they do not have a one-to-one physical target range and are rejected here.
        """
        result = {}
        for robot_id, spec in self.context["actions"].items():
            values = []
            for index, joint_id in enumerate(spec["ids"]):
                if joint_id not in spec["joint_target_ranges"]:
                    raise ValueError(f"{joint_id} is not a direct physical joint action")
                lower, upper = spec["joint_target_ranges"][joint_id]
                target = float(targets[joint_id])
                if not np.isfinite(target) or not np.isfinite([lower, upper]).all() or upper <= lower:
                    raise ValueError(f"Invalid target or physical range for {joint_id}")
                fraction = (np.clip(target, lower, upper) - lower) / (upper - lower)
                values.append(spec["low"][index] + fraction * (spec["high"][index] - spec["low"][index]))
            result[robot_id] = np.asarray(values, dtype=spec["dtype"])
        return result
