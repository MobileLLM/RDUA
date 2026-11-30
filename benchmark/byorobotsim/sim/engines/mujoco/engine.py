"""MuJoCo engine entry point."""

from __future__ import annotations

from ...core import CompositeRobot, RobotMount, Workspace
from ..base import (
    BaseEngine,
    BaseRuntime,
    RobotDescriptionArtifact,
    SceneDescriptionArtifact,
    SimulationConfig,
)
from .runtime import MujocoRuntime
from .serializer_robot import serialize_robot
from .serializer_scene import serialize_scene


class MujocoEngine(BaseEngine):
    """Own a serialized MJCF robot and its current MuJoCo runtime."""

    name = "mujoco"

    def _serialize_robot(self, robot: CompositeRobot) -> RobotDescriptionArtifact:
        """Translate a resolved robot to MJCF."""
        return serialize_robot(robot)

    def _serialize_scene(
        self,
        robot: CompositeRobot,
        robot_artifact: RobotDescriptionArtifact,
        workspace: Workspace,
        mounts: tuple[RobotMount, ...],
    ) -> SceneDescriptionArtifact:
        """Translate the current robot and workspace to complete MJCF."""
        return serialize_scene(robot, robot_artifact, workspace, mounts)

    def create_runtime(self, config: SimulationConfig) -> BaseRuntime:
        """Create and retain mutable MuJoCo state."""
        runtime_class = MujocoRuntime
        if config.simulation_device != "cpu":
            from .warp_runtime import MujocoWarpRuntime
            runtime_class = MujocoWarpRuntime
        runtime = runtime_class(
            self._require_robot(),
            self.scene_artifact or self._require_robot_artifact(),
            config,
        )
        return self._replace_runtime(runtime)
