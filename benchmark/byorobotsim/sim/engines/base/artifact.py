"""Shared robot-description artifact contract for simulation engines."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Literal

from ...core.types import Transform

if TYPE_CHECKING:
    from ...core.workspace import Workspace
    from ...core.mount import RobotAttachment


@dataclass(frozen=True)
class RobotDescriptionArtifact:
    """Serialized robot data and the runtime names derived from it."""

    format: Literal["mjcf", "urdf"]
    xml: str
    assets: dict[str, bytes] = field(default_factory=dict)
    joint_name_by_id: dict[str, str] = field(default_factory=dict)
    link_name_by_module_id: dict[str, str] = field(default_factory=dict)
    actuator_name_by_id: dict[str, str] = field(default_factory=dict)
    joint_control_meta: dict[str, dict[str, Any]] = field(default_factory=dict)


@dataclass(frozen=True)
class SceneDescriptionArtifact:
    """Prepared full-scene input for one backend runtime."""

    format: Literal["mjcf", "sapien"]
    robot: RobotDescriptionArtifact
    workspace: Workspace
    xml: str | None = None
    robot_root_pose: Transform = (
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0, 0.0),
    )
    fixed_robot_root: bool = False
    attachments: tuple[RobotAttachment, ...] = ()
