"""Common setup and observation helpers for the two-chamber tasks."""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

from gymnasium import spaces
import numpy as np

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.workspace import Workspace


class CellTask(RobotTaskGymnasium):
    """Compose the selected scenario before creating its mounted robot runtime."""

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load authored task geometry and register its declared observation fields."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        self.load_task_geometry(workspace)
        super().__init__(robots, workspace, mounts=mounts, initial_pose=initial_pose,
                         engine=engine, sim_config=sim_config, gym_config=gym_config)
        self.extend_observation_space({
            key: spaces.Box(-np.inf, np.inf, shape=tuple(field["shape"]), dtype=np.float32)
            for key, field in self.task_document["extended_observations"].items()
        })

    def load_task_geometry(self, workspace: Workspace) -> None:
        """Read asset-specific data before constructing the runtime."""

    def outcome(self, success: bool, metrics: dict, *, failure: str = "") -> TaskEvaluation:
        """Return a terminal outcome and award success only once per reset."""
        success = bool(success and not failure)
        return TaskEvaluation(reward=float(success and not self._success_awarded), success=success,
                              failure=bool(failure), metrics=metrics, language_feedback=failure)
