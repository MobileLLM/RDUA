"""Stateful simulation engine contract."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Literal

from ...core import CompositeRobot
from .artifact import RobotDescriptionArtifact, SceneDescriptionArtifact
from .runtime import BaseRuntime, SimulationConfig

if TYPE_CHECKING:
    from ...core.mount import RobotMount
    from ...core.workspace import Workspace


EngineName = Literal["mujoco", "sapien"]


class BaseEngine(ABC):
    """Own one serialized robot and its current native runtime."""

    name: EngineName

    def __init__(self) -> None:
        """Initialize an engine without a robot or native runtime."""
        self.robot: CompositeRobot | None = None
        self.robot_artifact: RobotDescriptionArtifact | None = None
        self.scene_artifact: SceneDescriptionArtifact | None = None
        self.runtime: BaseRuntime | None = None

    def serialize_robot(self, robot: CompositeRobot) -> RobotDescriptionArtifact:
        """Serialize and retain a resolved robot without native allocation."""
        artifact = self._serialize_robot(robot)
        self.close()
        self.robot = robot
        self.robot_artifact = artifact
        self.scene_artifact = None
        return artifact

    def serialize_scene(
        self,
        workspace: Workspace,
        *,
        mounts: tuple[RobotMount, ...] = (),
    ) -> SceneDescriptionArtifact:
        """Prepare a full runtime scene using the most recently serialized robot."""
        robot_artifact = self._require_robot_artifact()
        robot = self._require_robot()
        artifact = self._serialize_scene(
            robot, robot_artifact, workspace, tuple(mounts)
        )
        self.close()
        self.scene_artifact = artifact
        return artifact

    @property
    def robot_xml(self) -> str:
        """Return the serialized MJCF or URDF text for the current robot."""
        return self._require_robot_artifact().xml

    @abstractmethod
    def _serialize_robot(self, robot: CompositeRobot) -> RobotDescriptionArtifact:
        """Translate a resolved robot into an engine description artifact."""
        raise NotImplementedError

    @abstractmethod
    def _serialize_scene(
        self,
        robot: CompositeRobot,
        robot_artifact: RobotDescriptionArtifact,
        workspace: Workspace,
        mounts: tuple[RobotMount, ...],
    ) -> SceneDescriptionArtifact:
        """Prepare a complete scene artifact from robot and workspace."""
        raise NotImplementedError

    @abstractmethod
    def create_runtime(
        self,
        config: SimulationConfig,
    ) -> BaseRuntime:
        """Create and retain a runtime from the prepared scene or robot artifact."""
        raise NotImplementedError

    def close(self) -> None:
        """Release the current native runtime while retaining robot XML."""
        if self.runtime is None:
            return
        self.runtime.close()
        self.runtime = None

    def _replace_runtime(self, runtime: BaseRuntime) -> BaseRuntime:
        """Install a successfully created runtime and close its predecessor."""
        previous = self.runtime
        if previous is not None:
            try:
                previous.close()
            except Exception:
                runtime.close()
                raise
        self.runtime = runtime
        return runtime

    def _require_robot(self) -> CompositeRobot:
        """Return the current robot or report a missing serialization step."""
        if self.robot is None:
            raise RuntimeError(
                "serialize_robot(robot) must be called before create_runtime()"
            )
        return self.robot

    def _require_robot_artifact(self) -> RobotDescriptionArtifact:
        """Return the current artifact or report a missing serialization step."""
        if self.robot_artifact is None:
            raise RuntimeError(
                "serialize_robot(robot) must be called before accessing robot XML"
            )
        return self.robot_artifact
