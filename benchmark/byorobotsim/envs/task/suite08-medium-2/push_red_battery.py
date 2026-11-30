"""Push a red battery along rack level 3 into its visible far-side target circle."""

from __future__ import annotations

from dataclasses import replace
import math
from typing import Any, Mapping

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody

from ..suite08_easy_1._battery_task import BatteryTask
from .._observations import frame_array


class PushRedBatteryTask(BatteryTask):
    """Require robot-driven sliding on the same shelf, with no lift during the episode."""

    TASK_ID = "push_red_battery"
    GOALS = (("red_battery", "target_surface"),)
    TARGET_OFFSET = (-.13, .18, 0.)
    TARGET_RADIUS_M = .065

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Add a thin painted red circle to the same physical shelf in both native engines."""
        del seed
        offset = (*cls.TARGET_OFFSET[:2], .00015)
        marker = WorkspaceBody("red_push_circle", pose=workspace.region_world_pose("rack_level03", offset),
            visuals=(GeometrySpec("paint", "cylinder", (cls.TARGET_RADIUS_M, .0001), rgba=(.90, .018, .025, 1.)),))
        return replace(workspace, fixtures={**workspace.fixtures, marker.id: marker})

    def __init__(self, **kwargs: Any) -> None:
        """Create the common battery scene and declare the episode's push history observation."""
        self._push_contact_seen = False
        self._push_violation = False
        self._push_origin = np.zeros(3)
        super().__init__(**kwargs)
        self.extend_observation_space({"push_state": spaces.Box(0., 1., (2,), dtype=np.float32)})

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear push history and remember the canonical source away from the circle."""
        super().on_reset(options)
        self._push_contact_seen = False
        self._push_violation = False
        self._push_origin = np.asarray(self.runtime.entity_pose("red_battery").position)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the circle center rather than the entire shelf's center as the target."""
        observation = dict(super().observe_task())
        observation["target_frames"] = np.asarray([frame_array(*self.target_pose("rack_level03", self.TARGET_OFFSET))])
        observation["push_state"] = np.asarray([self._push_contact_seen, self._push_violation], dtype=np.float32)
        return observation

    def _sample_push(self) -> None:
        """Latch any lift, tipping, shelf departure, and actual moving robot contact each physics tick."""
        metrics = self.placement_metrics("red_battery", "rack_level03")
        self._push_violation |= (not metrics["valid"] or metrics.get("footprint_margin_m", -1.) < -.0001
            or abs(metrics.get("height_error_m", 1.)) > .004
            or metrics.get("upright_cosine", 0.) < math.cos(math.radians(15)))
        state = self.runtime.body_state("red_battery")
        moving = np.linalg.norm(state.linear_velocity_m_s[:2]) > .001
        self._push_contact_seen |= moving and bool(metrics.get("held", False))

    def evaluate_task(self) -> TaskEvaluation:
        """Reward a released cell inside the circle only after an uninterrupted physical push."""
        self._sample_push()
        metrics = self.placement_metrics("red_battery", "rack_level03", offset=self.TARGET_OFFSET, radius=self.TARGET_RADIUS_M)
        position = np.asarray(self.runtime.entity_pose("red_battery").position)
        distance = float(np.linalg.norm(position[:2] - self._push_origin[:2]))
        invalid = not metrics["valid"]
        success = (not invalid and metrics["placed"] and self._push_contact_seen
                   and not self._push_violation and distance >= .20)
        return TaskEvaluation(float(success and not self._success_awarded), bool(success),
            failure=bool(invalid or self._push_violation),
            metrics={**metrics, "push_contact_seen": bool(self._push_contact_seen),
                     "push_rule_violated": bool(self._push_violation), "displacement_m": distance},
            language_feedback="Keep the battery upright on rack level 3 and push without lifting."
                              if self._push_violation else "")

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Observe every physics tick so a brief lift between control observations cannot pass."""
        if self._mount_constraint_failed:
            return super().step(action)
        bounded = self._validated_action(action)
        targets = self.action_to_targets(bounded)
        self.before_step(bounded, targets)
        self.runtime.set_targets(targets)
        self._sample_push()
        for _ in range(self._physics_steps_per_action):
            self.runtime.step(1)
            self._sample_push()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded))
        limit = self.gym_config.max_episode_time_sec
        truncated = bool((limit is not None and self.runtime.time >= limit - 1e-9) or self.is_truncated(observation))
        return observation, reward, self.is_terminated(observation), truncated, self._info(observation, action=bounded)
