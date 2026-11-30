"""SAPIEN engine entry point."""

from __future__ import annotations

from ...core import CompositeRobot, RobotMount, Workspace
from ..base import (
    BaseEngine,
    BaseRuntime,
    RobotDescriptionArtifact,
    SceneDescriptionArtifact,
    SimulationConfig,
)
from .runtime import SapienRuntime
from .serializer_robot import serialize_robot
from .serializer_scene import serialize_scene


class SapienEngine(BaseEngine):
    """Own a serialized URDF robot and its current SAPIEN runtime."""

    name = "sapien"

    def _serialize_robot(self, robot: CompositeRobot) -> RobotDescriptionArtifact:
        """Translate a resolved robot to URDF."""
        return serialize_robot(robot)

    def _serialize_scene(
        self,
        robot: CompositeRobot,
        robot_artifact: RobotDescriptionArtifact,
        workspace: Workspace,
        mounts: tuple[RobotMount, ...],
    ) -> SceneDescriptionArtifact:
        """Prepare an immutable SAPIEN workspace build plan."""
        return serialize_scene(robot, robot_artifact, workspace, mounts)

    def create_runtime(self, config: SimulationConfig) -> BaseRuntime:
        """Create and retain mutable SAPIEN state."""
        runtime_class = SapienRuntime
        if config.simulation_device != "cpu":
            from .gpu_runtime import SapienGpuRuntime
            runtime_class = SapienGpuRuntime
        runtime = runtime_class(
            self._require_robot(),
            self.scene_artifact or self._require_robot_artifact(),
            config,
        )
        return self._replace_runtime(runtime)
