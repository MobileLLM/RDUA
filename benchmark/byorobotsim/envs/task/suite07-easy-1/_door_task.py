"""Shared physical hinge evaluation for opening and closing the incubator."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation


class IncubatorDoorTask(RobotTaskGymnasium):
    """Evaluate the incubator's actual hinge angle with inclusive angular thresholds."""

    GOAL: str
    OPEN_ANGLE_RAD = math.pi / 3
    CLOSED_TOLERANCE_RAD = math.radians(2)

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load the YAML reset pose and confirm the hinge can reach the requested angle."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        source = workspace.fixture_articulations["incubator"].source
        joint = ET.parse(source.sapien_path).find("joint[@name='door_hinge']")
        if joint is None or joint.get("type") != "revolute" or joint.find("limit") is None:
            raise ValueError("The incubator requires a limited revolute door_hinge")
        self.lower, self.upper = [float(joint.find("limit").get(key)) for key in ("lower", "upper")]
        if not math.isclose(self.lower, 0.) or not math.pi / 2 <= self.upper < math.inf:
            raise ValueError("The incubator hinge must start at zero and open at least 90 degrees")
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "door_joint_state": spaces.Box(-np.inf, np.inf, shape=(1,), dtype=np.float32),
            "door_joint_target": spaces.Box(0., np.inf, shape=(1,), dtype=np.float32),
        })

    @property
    def threshold(self) -> float:
        """Return the inclusive opening threshold or closing tolerance in radians."""
        return self.OPEN_ANGLE_RAD if self.GOAL == "open" else self.CLOSED_TOLERANCE_RAD

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the live hinge and desired angle, using zero as the closed target."""
        angle = self.runtime.articulation_joint_state("incubator", "door_hinge").position_rad
        target = self.OPEN_ANGLE_RAD if self.GOAL == "open" else 0.
        return {"door_joint_state": np.asarray([angle], dtype=np.float32),
                "door_joint_target": np.asarray([target], dtype=np.float32)}

    def evaluate_task(self) -> TaskEvaluation:
        """Reward opening to at least 60 degrees or closing within two degrees of zero."""
        angle = float(self.runtime.articulation_joint_state("incubator", "door_hinge").position_rad)
        invalid = not math.isfinite(angle) or not self.lower - .0088 <= angle <= self.upper + .0088
        reached = angle >= self.threshold - 1e-7 if self.GOAL == "open" else abs(angle) <= self.threshold + 1e-7
        success = not invalid and reached
        return TaskEvaluation(reward=float(success and not self._success_awarded), success=success, failure=invalid,
                              metrics={"door_hinge_position_rad": angle, "threshold_rad": self.threshold},
                              language_feedback="Invalid incubator hinge state." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Include the selected joint, task, and angle threshold in episode information."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID,
                "entity_id": "incubator", "joint_id": "door_hinge", "threshold_rad": self.threshold}
