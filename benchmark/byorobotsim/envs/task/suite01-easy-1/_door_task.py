"""Shared scene loading, observations, and hinge evaluation for workspace 01_door."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation


class DoorTask(RobotTaskGymnasium):
    """Evaluate every live door hinge against its fixed open or closed endpoint."""

    TARGET_PERCENT: float
    TOLERANCE_PERCENT = 2.0
    ROUNDING_TOLERANCE_PERCENT = 100.0 * float(np.finfo(np.float32).eps)
    ENTITY_ID = "door"
    JOINT_ID = "door_hinge"

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Compose the task's declarative reset pose and read the asset's hinge limits."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        door = workspace.fixture_articulations[self.ENTITY_ID]
        articulation = ET.parse(door.source.sapien_path).getroot()
        primary_joint = articulation.find(f"joint[@name='{self.JOINT_ID}']")
        if primary_joint is None:
            raise ValueError("Workspace 01_door must provide the revolute door_hinge joint")
        joints = [primary_joint, *[joint for joint in articulation.findall("joint")
                                  if joint.get("name", "").startswith(f"{self.JOINT_ID}_")]]
        limits = []
        for joint in joints:
            limit = joint.find("limit")
            if joint.get("type") != "revolute" or limit is None:
                raise ValueError(f"Door hinge {joint.get('name')} must be revolute with finite limits")
            lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
            if not math.isfinite(lower) or not math.isfinite(upper) or lower != 0.0 or upper <= lower:
                raise ValueError("Each door hinge must range from zero (closed) to a finite positive angle (open)")
            limits.append((lower, upper))
        self.door_joint_ids = tuple(joint.attrib["name"] for joint in joints)
        self.closed_positions_rad, self.open_positions_rad = np.asarray(limits, dtype=float).T
        self.closed_position_rad = float(self.closed_positions_rad[0])
        self.open_position_rad = float(self.open_positions_rad[0])
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "door_joint_state": spaces.Box(-np.inf, np.inf, shape=(len(self.door_joint_ids),), dtype=np.float32),
            "door_joint_target": spaces.Box(-np.inf, np.inf, shape=(len(self.door_joint_ids),), dtype=np.float32),
        })

    def _door_state(self) -> tuple[np.ndarray, np.ndarray]:
        """Return every live hinge angle and its unclamped opening percentage."""
        positions = np.asarray([self.runtime.articulation_joint_state(self.ENTITY_ID, joint_id).position_rad
                                for joint_id in self.door_joint_ids], dtype=float)
        percents = 100.0 * (positions - self.closed_positions_rad) / (
            self.open_positions_rad - self.closed_positions_rad)
        return positions, percents

    def _door_metrics(self, positions: np.ndarray, percents: np.ndarray) -> dict[str, float]:
        """Report each hinge and retain primary-hinge metrics with the worst endpoint error."""
        errors = np.abs(percents - self.TARGET_PERCENT)
        metrics = {"door_hinge_position_rad": float(positions[0]), "door_open_percent": float(percents[0]),
                   "door_error_percent": float(np.max(errors))}
        for joint_id, position, percent, error in zip(self.door_joint_ids, positions, percents, errors):
            metrics.update({f"{joint_id}_position_rad": float(position),
                            f"{joint_id}_open_percent": float(percent), f"{joint_id}_error_percent": float(error)})
        return metrics

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose live hinge state and the goal when privileged observations are enabled."""
        position, _ = self._door_state()
        target = self.closed_positions_rad + self.TARGET_PERCENT / 100.0 * (
            self.open_positions_rad - self.closed_positions_rad)
        return {
            "door_joint_state": np.asarray(position, dtype=np.float32),
            "door_joint_target": np.asarray(target, dtype=np.float32),
        }

    def evaluate_task(self) -> TaskEvaluation:
        """Require every hinge at the requested endpoint and reject any non-finite state."""
        position, percent = self._door_state()
        error = float(np.max(np.abs(percent - self.TARGET_PERCENT)))
        invalid = not bool(np.all(np.isfinite(position)) and np.all(np.isfinite(percent)))
        # SAPIEN stores joint angles as float32, including exact tolerance boundaries.
        success = not invalid and (error <= self.TOLERANCE_PERCENT or math.isclose(
            error, self.TOLERANCE_PERCENT, rel_tol=0.0, abs_tol=self.ROUNDING_TOLERANCE_PERCENT))
        return TaskEvaluation(
            reward=float(success and not self._success_awarded), success=success, failure=invalid,
            metrics=self._door_metrics(position, percent),
            language_feedback="Door hinge state is non-finite." if invalid else "",
        )

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report the current door pose and fixed success threshold, including after reset."""
        position, percent = self._door_state()
        return {
            **super().get_task_info(observation, action), "task_id": self.TASK_ID,
            "door_joint_id": self.JOINT_ID, "door_joint_ids": self.door_joint_ids,
            **self._door_metrics(position, percent),
            "target_percent": self.TARGET_PERCENT, "tolerance_percent": self.TOLERANCE_PERCENT,
            "door_closed_position_rad": self.closed_position_rad,
            "door_open_position_rad": self.open_position_rad,
        }
