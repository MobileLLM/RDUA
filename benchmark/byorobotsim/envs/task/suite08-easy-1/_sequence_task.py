"""Sample ordered drawer cycles and battery workflows at every physics tick."""

from __future__ import annotations

import math
from typing import Any, Mapping
import xml.etree.ElementTree as ET

from gymnasium import spaces
import numpy as np

from byorobotsim.sim import TaskEvaluation

from ._battery_task import BatteryTask
from ._drawer_task import DrawerTask


class DrawerSequenceMixin:
    """Share resettable stage history and per-tick observation for drawer sequences."""

    STAGES: tuple[str, ...]
    JOINT_ID: str

    def __init__(self, **kwargs: Any) -> None:
        """Initialize sequence history before constructing the inherited task scene."""
        self._stage = 0
        self._order_violation = False
        super().__init__(**kwargs)
        source = self.workspace.fixture_articulations["machine"].source
        limit = ET.parse(source.sapien_path).find(f"joint[@name='{self.JOINT_ID}']/limit")
        self._drawer_lower, self._drawer_upper = [float(limit.get(key)) * source.scale for key in ("lower", "upper")]
        self.extend_observation_space({"sequence_state": spaces.Box(0., np.inf, (3,), dtype=np.float32)})

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear intermediate events and any latched ordering failure each episode."""
        super().on_reset(options)
        self._stage = 0
        self._order_violation = False

    def _drawer_state(self) -> tuple[float, float, bool]:
        """Return the selected physical slider's finite extension and velocity."""
        state = self.runtime.articulation_joint_state("machine", self.JOINT_ID)
        position, speed = float(state.position_rad), float(state.velocity_rad_s)
        valid = math.isfinite(position) and math.isfinite(speed) and self._drawer_lower - .005 <= position <= self._drawer_upper + .005
        return position, speed, valid

    def _drawer_reached(self, goal: str) -> bool:
        """Use the same 90 percent opening and 10 mm closing thresholds as single tasks."""
        position, speed, valid = self._drawer_state()
        threshold = self._drawer_lower + .9 * (self._drawer_upper - self._drawer_lower)
        return bool(valid and abs(speed) <= .02 and (position >= threshold - 1e-7 if goal == "open"
                                                    else abs(position - self._drawer_lower) <= .010 + 1e-7))

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Append recorded progress to the underlying drawer or battery observations."""
        observation = dict(super().observe_task())
        observation["sequence_state"] = np.asarray([self._stage, len(self.STAGES), self._order_violation], dtype=np.float32)
        return observation

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Capture short-lived intermediate drawer states within one control interval."""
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


class DrawerCycleTask(DrawerSequenceMixin, DrawerTask):
    """Require the opposite drawer state before crediting the requested final state."""

    def _sample_sequence(self) -> None:
        """Record one settled open or closed intermediate state in authored order."""
        self._order_violation |= not self._drawer_state()[2]
        if self._stage < len(self.STAGES) and self._drawer_reached(self.STAGES[self._stage]):
            self._stage += 1

    def evaluate_task(self) -> TaskEvaluation:
        """Reject an unchanged final pose unless the complete cycle was observed first."""
        self._sample_sequence()
        success = not self._order_violation and self._stage == len(self.STAGES) and self._drawer_reached(self.STAGES[-1])
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=self._order_violation,
            metrics={"completed_stages": self._stage, "total_stages": len(self.STAGES),
                     "extension_m": self._drawer_state()[0], "drawer_joint_id": self.JOINT_ID})


class MachineSequenceTask(DrawerSequenceMixin, BatteryTask):
    """Require drawer access before stable transfers and any requested final closure."""

    def __init__(self, **kwargs: Any) -> None:
        """Add the selected drawer state to the battery workflow's progress observations."""
        super().__init__(**kwargs)
        self.extend_observation_space({"drawer_joint_state": spaces.Box(-np.inf, np.inf, (2,), dtype=np.float32)})

    def _sample_sequence(self) -> None:
        """Reject premature transfers or closure and record every settled workflow stage."""
        self._order_violation |= not self._drawer_state()[2]
        if self._order_violation or self._stage >= len(self.STAGES):
            return
        stage = self.STAGES[self._stage]
        placement = BatteryTask.evaluate_task(self)
        self._order_violation |= bool(placement.failure)
        if stage == "open":
            # Every transfer belongs after access, including either half of a swap.
            if any(placement.metrics[identifier].get("placed", False) for identifier, _ in self.goal_regions):
                self._order_violation = True
            elif self._drawer_reached("open"):
                self._stage += 1
        elif stage == "place":
            threshold = self._drawer_lower + .9 * (self._drawer_upper - self._drawer_lower)
            if self._drawer_state()[0] < threshold - 1e-7:
                self._order_violation = True
            elif placement.success:
                self._stage += 1
        elif self._drawer_reached("close") and placement.success:
            self._stage += 1

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Report the live drawer joint alongside object poses and ordered progress."""
        observation = dict(super().observe_task())
        observation["drawer_joint_state"] = np.asarray(self._drawer_state()[:2], dtype=np.float32)
        return observation

    def evaluate_task(self) -> TaskEvaluation:
        """Require all recorded stages and retain every final battery and drawer goal."""
        self._sample_sequence()
        placement = BatteryTask.evaluate_task(self)
        final_drawer = self._drawer_reached("close" if self.STAGES[-1] == "close" else "open")
        invalid = bool(self._order_violation or placement.failure)
        success = bool(not invalid and self._stage == len(self.STAGES) and placement.success and final_drawer)
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
            metrics={**placement.metrics, "completed_stages": self._stage, "total_stages": len(self.STAGES),
                     "order_violation": self._order_violation, "extension_m": self._drawer_state()[0]},
            language_feedback="Open the drawer before transferring batteries, then close it when requested." if invalid else "")
