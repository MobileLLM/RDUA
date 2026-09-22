"""Observation-only hold policy for simulation smoke tests."""

from __future__ import annotations

import numpy as np


class Controller:
    """Minimal stateful controller using only public observations and metadata."""

    def __init__(self, context):
        """Store action bounds; each episode constructs a fresh instance."""
        self.context = context
        self.targets = None

    def control(self, obs):
        """Hold initial joint positions where action and physical joint IDs match."""
        if self.targets is None:
            positions = dict(zip(self.context["joint_ids"], obs["joint_position"]))
            self.targets = {}
            for robot_id, spec in self.context["actions"].items():
                values = []
                for index, key in enumerate(spec["ids"]):
                    if key in spec["joint_target_ranges"]:
                        lower, upper = spec["joint_target_ranges"][key]
                        fraction = (positions[key] - lower) / (upper - lower)
                        values.append(spec["low"][index] + fraction * (spec["high"][index] - spec["low"][index]))
                    else:
                        # Logical grippers start open; jaw positions are not actions.
                        values.append(spec["low"][index])
                self.targets[robot_id] = np.clip(values, spec["low"], spec["high"]).astype(np.float32)
        return {key: value.copy() for key, value in self.targets.items()}
