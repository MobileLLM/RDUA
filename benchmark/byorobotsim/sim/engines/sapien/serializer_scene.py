"""Prepare immutable SAPIEN workspace scene build plans."""

from __future__ import annotations

from ...core import (
    CompositeRobot,
    RobotMount,
    primary_robot_mount,
    resolve_robot_mount,
)
from ...core.workspace import Workspace
from ...core.mount import resolve_robot_attachments
from ..base import RobotDescriptionArtifact, SceneDescriptionArtifact, validate_scene


def serialize_scene(
    robot: CompositeRobot,
    robot_artifact: RobotDescriptionArtifact,
    workspace: Workspace,
    mounts: tuple[RobotMount, ...] = (),
) -> SceneDescriptionArtifact:
    """Validate and retain a SAPIEN scene plan without native allocation."""
    validate_scene(
        robot_artifact,
        workspace,
        supported_shapes=("box", "sphere", "cylinder", "mesh"),
    )
    camera_ids = [camera.id for camera in (*robot.cameras, *workspace.rendering.cameras)]
    if len(camera_ids) != len(set(camera_ids)):
        raise ValueError("Task camera IDs must be unique across robot and workspace")
    mount = primary_robot_mount(mounts)
    robot_root_pose = (
        ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        if mount is None
        else resolve_robot_mount(robot, workspace, mount)
    )
    return SceneDescriptionArtifact(
        format="sapien", robot=robot_artifact, workspace=workspace,
        robot_root_pose=robot_root_pose, fixed_robot_root=mount is not None,
        attachments=resolve_robot_attachments(robot, workspace, mounts),
    )


__all__ = ["serialize_scene"]
