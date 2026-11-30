"""Evaluate passive machine-tray sliders against their authored metric limits."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Mapping
import xml.etree.ElementTree as ET

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation


class DrawerTask(RobotTaskGymnasium):
    """Open or close one selected physical drawer without credit for another drawer."""

    JOINT_ID: str
    GOAL: str

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Compose the YAML reset and read the selected prismatic joint's physical limits."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        source = workspace.fixture_articulations["machine"].source
        joint = ET.parse(source.sapien_path).find(f"joint[@name='{self.JOINT_ID}']")
        if joint is None or joint.get("type") != "prismatic" or joint.find("limit") is None:
            raise ValueError(f"Expected a limited prismatic drawer joint: {self.JOINT_ID}")
        self.lower, self.upper = [float(joint.find("limit").get(key)) * source.scale for key in ("lower", "upper")]
        self.target = self.lower + .9 * (self.upper - self.lower) if self.GOAL == "open" else self.lower
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({"drawer_joint_state": spaces.Box(-np.inf, np.inf, (2,), dtype=np.float32),
                                       "drawer_joint_target": spaces.Box(-np.inf, np.inf, (1,), dtype=np.float32)})

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose extension and speed in metres and metres per second."""
        state = self.runtime.articulation_joint_state("machine", self.JOINT_ID)
        return {"drawer_joint_state": np.asarray([state.position_rad, state.velocity_rad_s], dtype=np.float32),
                "drawer_joint_target": np.asarray([self.target], dtype=np.float32)}

    def evaluate_task(self) -> TaskEvaluation:
        """Reward a settled drawer opened at least 90 percent or closed within 10 mm."""
        state = self.runtime.articulation_joint_state("machine", self.JOINT_ID)
        position, speed = float(state.position_rad), float(state.velocity_rad_s)
        invalid = not all(map(math.isfinite, (position, speed))) or not self.lower - .005 <= position <= self.upper + .005
        reached = position >= self.target - 1e-7 if self.GOAL == "open" else abs(position - self.lower) <= .010 + 1e-7
        success = not invalid and reached and abs(speed) <= .02
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
            metrics={"drawer_joint_id": self.JOINT_ID, "extension_m": position, "speed_m_s": speed,
                     "target_m": self.target}, language_feedback="Invalid drawer state." if invalid else "")
