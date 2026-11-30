"""Typed composition of a robot with a reusable workspace."""

from __future__ import annotations

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET
from typing import Any, Literal, Mapping

from .spatial import (
    compose_transform,
    quat_from_axis_angle,
    quat_inv,
    quat_mul,
    rotate_vec,
)
from .types import Transform
from .faces import (
    RobotFace,
    VoxelFace,
    parse_face_ref,
)
from .robot import CompositeRobot, RobotMountFrame
from .workspace import NormalizedObjectAsset, Workspace, WorkspaceFrame


@dataclass(frozen=True)
class RobotMount:
    """Connect one voxel face or embodiment mount frame to a workspace frame."""

    role: Literal["primary", "secondary"]
    robot_face: RobotFace | None
    workspace_frame: WorkspaceFrame
    twist_rad: float = 0.0
    robot_frame: RobotMountFrame | None = None

    def __post_init__(self) -> None:
        """Validate role-specific fields before scene composition."""
        if self.role not in {"primary", "secondary"}:
            raise ValueError(
                "Robot mount role must be 'primary' or 'secondary'"
            )
        if (self.robot_face is None) == (self.robot_frame is None):
            raise ValueError("Robot mount must select exactly one face or mount frame")

    @classmethod
    def mount(
        cls,
        robot_face: RobotFace,
        workspace_frame: WorkspaceFrame,
        *,
        role: Literal["primary", "secondary"],
        twist_rad: float = 0.0,
    ) -> "RobotMount":
        """Create one robot-to-workspace mount with the supplied role."""
        return cls(role, robot_face, workspace_frame, twist_rad)

    @classmethod
    def frame(
        cls,
        robot_frame: RobotMountFrame,
        workspace_frame: WorkspaceFrame,
        *,
        role: Literal["primary", "secondary"],
        twist_rad: float = 0.0,
    ) -> "RobotMount":
        """Create one named embodiment-frame mount with the supplied role."""
        return cls(role, None, workspace_frame, twist_rad, robot_frame)


def _require_voxel(robot: CompositeRobot):
    """Return a modular robot's voxel topology for legacy face mounting."""
    if robot.voxel is None:
        raise ValueError("Imported embodiments must use a named robot_frame mount")
    return robot.voxel


def primary_robot_mount(mounts: tuple[RobotMount, ...]) -> RobotMount | None:
    """Return the sole primary mount and reject ambiguous compositions."""
    primary_mounts = tuple(
        mount for mount in mounts if mount.role == "primary"
    )
    if len(primary_mounts) > 1:
        raise ValueError("A task world can define at most one primary mount")
    return primary_mounts[0] if primary_mounts else None


@dataclass(frozen=True)
class RobotAttachment:
    """Rigidly join a robot link to a workspace body using a body-local transform."""

    robot_link_id: str
    workspace_frame: WorkspaceFrame
    robot_in_workspace: Transform


def mount_link_frame(robot: CompositeRobot, mount: RobotMount) -> tuple[str, RobotMountFrame]:
    """Resolve named or voxel attachment faces into physical link-local coordinates."""
    if mount.robot_frame is not None:
        frame = mount.robot_frame
        link_id = frame.parent_link_id or robot.root_link
    else:
        voxel = _require_voxel(robot)
        reference = mount.robot_face
        assert reference is not None
        face = voxel.module_faces(reference.owner_id)[reference.face_id]
        link_id = robot.module_links[(reference.owner_id, face.frame)]
        face_positions = [robot.mount_face_position(parse_face_ref(f"{reference.owner_id}:{face_id}", voxel.modules))
                          for face_id in voxel.module_faces(reference.owner_id)]
        dimensions = [max(point[axis] for point in face_positions) - min(point[axis] for point in face_positions)
                      for axis in range(3)]
        tangents = [rotate_vec(face.local_quat, axis) for axis in ((1, 0, 0), (0, 1, 0))]
        size = tuple(sum(abs(tangent[axis]) * dimensions[axis] for axis in range(3)) for tangent in tangents)
        frame = RobotMountFrame(reference.token(), (robot.mount_face_position(reference), face.local_quat),
                                size, link_id)
    if link_id not in {link.id for link in robot.links}:
        raise ValueError(f"Mount references unknown robot link '{link_id}'")
    return link_id, frame


def resolve_robot_attachments(
    robot: CompositeRobot, workspace: Workspace, mounts: tuple[RobotMount, ...],
) -> tuple[RobotAttachment, ...]:
    """Resolve non-root secondary mounts into rigid loop-closure constraints."""
    attachments = []
    for mount in mounts:
        if mount.role != "secondary":
            continue
        link_id, face = mount_link_frame(robot, mount)
        if link_id == robot.root_link:
            continue
        workspace._validate_frame(mount.workspace_frame)
        attachments.append(RobotAttachment(
            link_id, mount.workspace_frame,
            _calculate_root_pose(mount.workspace_frame, face, twist_rad=mount.twist_rad),
        ))
    return tuple(attachments)


def load_robot_mount(
    robot: CompositeRobot, workspace: Workspace, root_mount_id: str,
    mounts: Mapping[str, Mapping[str, Any]],
) -> tuple[RobotMount, ...]:
    """Resolve atomic mount declarations, selecting the primary by its binding ID."""
    if root_mount_id not in mounts:
        raise ValueError(f"Task root mount '{root_mount_id}' is not declared")
    return load_robot_mounts(robot, workspace, {
        mount_id: {**declaration, "role": "primary" if mount_id == root_mount_id else "secondary"}
        for mount_id, declaration in mounts.items()
    })


def load_robot_mount_site(
    robot: CompositeRobot,
    workspace: Workspace,
    robot_face_token: str,
    mount_site_id: str,
) -> tuple[RobotMount, ...]:
    """Seat one root robot face at an atomic workspace mount frame."""
    return load_robot_mounts(robot, workspace, {
        "primary": {"role": "primary", "robot_face": robot_face_token, "mount": mount_site_id},
    })


def load_robot_mounts(
    robot: CompositeRobot,
    workspace: Workspace,
    declarations: Mapping[str, Mapping[str, Any]],
) -> tuple[RobotMount, ...]:
    """Resolve atomic mounts, allowing imported embodiments to yaw about the support normal."""
    mounts: list[RobotMount] = []
    for mount_id, declaration in declarations.items():
        if "region" in declaration or "position_uv_m" in declaration:
            raise ValueError(f"Mount '{mount_id}' must select an atomic 'mount'; region offsets are unsupported")
        if "mount_yaw" in declaration and robot.voxel is not None:
            raise ValueError(f"Mount '{mount_id}' cannot use mount_yaw with a modular robot")
        twist_rad = declaration.get("mount_yaw", 0.0)
        if (isinstance(twist_rad, bool) or not isinstance(twist_rad, (int, float))
                or not math.isfinite(twist_rad)):
            raise ValueError(f"Mount '{mount_id}' mount_yaw must be a finite angle in radians")
        role = declaration["role"]
        if role not in {"primary", "secondary"}:
            raise ValueError(f"Mount '{mount_id}' has an invalid role '{role}'")
        site_id = declaration["mount"]
        try:
            site = workspace.mounts[site_id]
        except KeyError:
            raise ValueError(f"Workspace '{workspace.id}' has no robot mount '{site_id}'") from None
        frame = site.frame
        if ("robot_frame" in declaration) == ("robot_face" in declaration):
            raise ValueError(f"Mount '{mount_id}' must select exactly one robot_frame or robot_face")
        if "robot_frame" in declaration:
            frame_id = declaration["robot_frame"]
            try:
                robot_frame = robot.mount_frames[frame_id]
            except KeyError:
                raise ValueError(f"Mount '{mount_id}' references unknown robot frame '{frame_id}'") from None
            mounts.append(RobotMount.frame(robot_frame, frame, role=role, twist_rad=twist_rad))
        else:
            voxel = _require_voxel(robot)
            robot_face = parse_face_ref(declaration["robot_face"], voxel.modules)
            if role == "primary" and robot_face.owner_id != voxel.root_module:
                raise ValueError(f"Mount '{mount_id}' must use a face on the rigid root module")
            try:
                voxel.module_faces(robot_face.owner_id)[robot_face.face_id]
            except KeyError:
                raise ValueError(f"Mount '{mount_id}' references unknown robot face '{robot_face.token()}'") from None
            mounts.append(RobotMount.mount(robot_face, frame, role=role))
    primary = primary_robot_mount(tuple(mounts))
    if primary is None:
        raise ValueError("A robot instance must declare exactly one primary mount")
    validate_secondary_robot_mounts(robot, workspace, tuple(mounts))
    return tuple(mounts)


def validate_secondary_robot_mounts(
    robot: CompositeRobot, workspace: Workspace, mounts: tuple[RobotMount, ...],
) -> None:
    """Validate fixed root mounts while allowing secondary articulated link constraints."""
    primary = primary_robot_mount(mounts)
    if primary is None:
        return
    primary_pose = resolve_robot_mount(robot, workspace, primary)
    for mount in mounts:
        if mount.role != "secondary":
            continue
        link_id, _ = mount_link_frame(robot, mount)
        if link_id != robot.root_link:
            workspace._validate_frame(mount.workspace_frame)
            continue
        expected_pose = _resolve_root_pose(robot, workspace, mount)
        position_error = max(
            abs(primary_pose[0][index] - expected_pose[0][index])
            for index in range(3)
        )
        quaternion_dot = abs(sum(
            primary_pose[1][index] * expected_pose[1][index]
            for index in range(4)
        ))
        if position_error > 1.0e-6 or quaternion_dot < 1.0 - 1.0e-6:
            raise ValueError(
                "Secondary mount does not agree with the primary mount's fixed "
                "robot-root pose"
            )


def resolve_robot_mount(robot: CompositeRobot, workspace: Workspace, mount: RobotMount) -> Transform:
    """Resolve a direct robot mount to one fixed world-space root pose."""
    if mount.role != "primary":
        raise ValueError("Only a primary mount can determine the robot root pose")
    return _resolve_root_pose(robot, workspace, mount)


def _resolve_root_pose(robot: CompositeRobot, workspace: Workspace, mount: RobotMount) -> Transform:
    """Resolve a root-module mount pose regardless of its declaration role."""
    if mount.robot_frame is not None:
        physical_robot_face = mount.robot_frame
        if physical_robot_face.parent_link_id not in (None, robot.root_link):
            raise ValueError("A primary mount must use a robot-root surface")
    else:
        voxel = _require_voxel(robot)
        face_ref = mount.robot_face
        assert face_ref is not None
        if face_ref.owner_id != voxel.root_module:
            raise ValueError("Robot mounts must use a face on the root module")
        try:
            robot_face = voxel.module_faces(face_ref.owner_id)[face_ref.face_id]
        except KeyError:
            raise ValueError(f"Unknown robot mount face '{face_ref.token()}'") from None
        physical_robot_face = VoxelFace(
            robot_face.face_id,
            robot_face.owner_id,
            robot.mount_face_position(face_ref),
            robot_face.local_quat,
            frame=robot_face.frame,
        )

    frame = mount.workspace_frame
    if frame.link_id is not None:
        asset = workspace.articulations.get(frame.entity_id)
        if asset is None or not asset.fixed_root or not isinstance(asset.source, NormalizedObjectAsset):
            raise ValueError("An asset mount requires a fixed normalized workspace root")
        root = ET.parse(asset.source.mujoco_path).find('./worldbody/body')
        if root is None or frame.link_id != root.get('name'):
            raise ValueError("Asset mounts must reference the fixed root link")
        body_pose = asset.root_pose
    else:
        try:
            body_pose = workspace.bodies[frame.entity_id].pose
        except KeyError:
            raise ValueError(
                f"Robot mount references unknown workspace body '{frame.entity_id}'"
            ) from None

    # Named embodiment frames use the same authored support orientation as voxel faces.
    local_pose = _calculate_root_pose(
        frame,
        physical_robot_face,
        twist_rad=mount.twist_rad,
    )
    return compose_transform(body_pose[0], body_pose[1], *local_pose)


def _calculate_root_pose(
    workspace_surface: WorkspaceFrame,
    robot_face: VoxelFace | RobotMountFrame,
    *,
    twist_rad: float,
) -> Transform:
    """Return the body-local robot-root pose that seats a face on a surface."""
    surface_position, surface_quaternion = workspace_surface.local_pose
    flip = quat_from_axis_angle((1.0, 0.0, 0.0), math.pi)
    twist = quat_from_axis_angle((0.0, 0.0, 1.0), twist_rad)
    robot_root_quaternion = quat_mul(
        quat_mul(quat_mul(surface_quaternion, twist), flip),
        quat_inv(robot_face.local_quat),
    )
    rotated_face_position = rotate_vec(robot_root_quaternion, robot_face.local_pos)

    robot_root_position = tuple(
        surface_position[index] - rotated_face_position[index]
        for index in range(3)
    )

    return robot_root_position, robot_root_quaternion
