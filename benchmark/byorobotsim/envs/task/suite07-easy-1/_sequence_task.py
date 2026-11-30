"""Record ordered laboratory operations at every physics tick."""

from __future__ import annotations

import math
from typing import Any, Mapping
import xml.etree.ElementTree as ET

from gymnasium import spaces
import numpy as np

from byorobotsim.sim import TaskEvaluation

from ._transfer_task import LaboratoryTransferTask


class LaboratorySequenceTask(LaboratoryTransferTask):
    """Require ordered access, stable labware placement, and any final door closure."""

    STAGES: tuple[str, ...]

    def __init__(self, **kwargs: Any) -> None:
        """Initialize episode history before composing the task and observation spaces."""
        self._stage = 0
        self._order_violation = False
        super().__init__(**kwargs)
        source = self.workspace.fixture_articulations["incubator"].source
        joint = ET.parse(source.sapien_path).find("joint[@name='door_hinge']/limit")
        self._door_lower, self._door_upper = [float(joint.get(key)) for key in ("lower", "upper")]
        self.extend_observation_space({
            "sequence_state": spaces.Box(0., np.inf, (3,), dtype=np.float32),
            "door_joint_state": spaces.Box(-np.inf, np.inf, (1,), dtype=np.float32),
        })

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear every intermediate-state latch and terminal order violation."""
        super().on_reset(options)
        self._stage = 0
        self._order_violation = False

    def _placement_at(self, region_id: str) -> TaskEvaluation:
        """Evaluate a temporary destination using the same physical placement checks."""
        previous = self.target_region_id, self.target_surface, self._rigid_support
        self.target_region_id = region_id
        self.target_surface = self.workspace.regions[region_id]
        source = self.workspace.fixture_articulations[self.target_surface.frame.entity_id].source
        self._rigid_support = len(ET.parse(source.sapien_path).findall("link")) == 1
        try:
            return LaboratoryTransferTask.evaluate_task(self)
        finally:
            self.target_region_id, self.target_surface, self._rigid_support = previous

    def _sample_sequence(self) -> None:
        """Latch one completed stage and reject transfers before opening or premature closure."""
        angle = float(self.runtime.articulation_joint_state("incubator", "door_hinge").position_rad)
        self._order_violation |= not math.isfinite(angle) or angle < self._door_lower - .0088 or angle > self._door_upper + .0088
        if self._order_violation or self._stage >= len(self.STAGES):
            return
        stage = self.STAGES[self._stage]
        if stage == "open":
            destination = next(item.split(":", 1)[1] for item in self.STAGES[self._stage + 1:] if item.startswith("place:"))
            # A final pose cannot retrospectively supply a missing door-opening event.
            if self._placement_at(destination).success:
                self._order_violation = True
            elif angle >= math.pi / 3 - 1e-7:
                self._stage += 1
        elif stage == "close":
            placement = self._placement_at(self.target_region_id)
            self._order_violation |= bool(placement.failure)
            if abs(angle) <= math.radians(2) + 1e-7 and placement.success:
                self._stage += 1
        else:
            destination = stage.split(":", 1)[1]
            needs_access = (self.source_region_id.startswith("incubator_")
                            or destination.startswith("incubator_"))
            if needs_access and angle < math.pi / 3 - 1e-7:
                self._order_violation = True
                return
            placement = self._placement_at(destination)
            self._order_violation |= bool(placement.failure)
            if placement.success:
                self._stage += 1

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the labware, final destination, hinge angle, and ordered progress."""
        observation = dict(super().observe_task())
        angle = self.runtime.articulation_joint_state("incubator", "door_hinge").position_rad
        observation["door_joint_state"] = np.asarray([angle], dtype=np.float32)
        observation["sequence_state"] = np.asarray([self._stage, len(self.STAGES), self._order_violation], dtype=np.float32)
        return observation

    def evaluate_task(self) -> TaskEvaluation:
        """Require recorded stage history and a still-valid final physical placement."""
        self._sample_sequence()
        placement = self._placement_at(self.target_region_id)
        angle = float(self.runtime.articulation_joint_state("incubator", "door_hinge").position_rad)
        door_reached = abs(angle) <= math.radians(2) + 1e-7 if self.STAGES[-1] == "close" else True
        invalid = bool(self._order_violation or placement.failure)
        success = bool(not invalid and self._stage == len(self.STAGES) and placement.success and door_reached)
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
            metrics={**placement.metrics, "completed_stages": self._stage, "total_stages": len(self.STAGES),
                     "order_violation": bool(self._order_violation), "door_angle_rad": angle},
            language_feedback="Follow the door and labware operations in their requested order." if invalid else "")

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Sample intermediate stages between every pair of native physics ticks."""
        if self._mount_constraint_failed:
            return super().step(action)
        bounded = self._validated_action(action)
        targets = self.action_to_targets(bounded)
        self.before_step(bounded, targets)
        self.runtime.set_targets(targets)
        self._sample_sequence()
        for _ in range(self._physics_steps_per_action):
            self.runtime.step(1)
            self._sample_sequence()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded))
        limit = self.gym_config.max_episode_time_sec
        truncated = bool((limit is not None and self.runtime.time >= limit - 1e-9) or self.is_truncated(observation))
        return observation, reward, self.is_terminated(observation), truncated, self._info(observation, action=bounded)
