"""Compose rigid arm-block supports underneath imported robot embodiments."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from types import MappingProxyType
from typing import Any, Mapping

from .faces import RobotFace, parse_face_ref
from .robot import CompositeRobot, GeometrySpec, PhysicalJoint, RobotFrame, RobotMountFrame
from .spatial import quat_from_axis_angle, quat_inv, quat_mul, rotate_vec
from .voxel import ArmModule, VoxelRobot, voxel_spec_from_document


@dataclass(frozen=True)
class BaseStructureSpec:
    """Resolve an arm-only support and its available workspace mounting faces."""

    voxel: VoxelRobot
    attachment_face: RobotFace
    mount_faces: tuple[RobotFace, ...]

    @classmethod
    def from_document(cls, document: Mapping[str, Any]) -> "BaseStructureSpec":
        """Check topology and reserve the face used by the imported robot."""
        voxel = VoxelRobot.from_spec("base_structure", voxel_spec_from_document(document))
        if any(not isinstance(module, ArmModule) for module in voxel.modules.values()):
            raise ValueError("A base structure may contain only rigid arm modules")
        attachment = parse_face_ref(document["robot_attachment"]["structure_face"], voxel.modules)
        occupied = {value for connection in document["connections"] for value in connection.values()}
        if attachment.token() in occupied:
            raise ValueError("The base structure robot attachment face is already connected")
        occupied.add(attachment.token())
        faces = tuple(RobotFace(voxel.root_module, face)
                      for face in voxel.module_faces(voxel.root_module)
                      if f"{voxel.root_module}:{face}" not in occupied)
        if not faces:
            raise ValueError("The base structure root needs an unused workspace mounting face")
        return cls(voxel, attachment, faces)


def compose_base_structure(robot: CompositeRobot, document: Mapping[str, Any]) -> CompositeRobot:
    """Attach an imported root to a physical support with a fixed face connection."""
    spec = BaseStructureSpec.from_document(document)
    declaration = document["robot_attachment"]
    try:
        robot_face = robot.mount_frames[declaration["robot_frame"]]
    except KeyError:
        raise ValueError(f"Unknown imported robot mount frame '{declaration['robot_frame']}'") from None
    if robot_face.parent_link_id not in (None, robot.root_link):
        raise ValueError("A base structure must attach to the imported robot root")
    support = CompositeRobot.from_voxel(spec.voxel)

    def scoped(name: str) -> str:
        """Keep support assets distinct from imported links, tools, and joints."""
        return f"base_structure__{name}"

    def geometry(item: GeometrySpec) -> GeometrySpec:
        """Namespace geometry IDs and their corresponding mesh references."""
        return replace(item, id=scoped(item.id), mesh=scoped(item.mesh) if item.mesh else None)

    links = tuple(replace(link, id=scoped(link.id), module_id=scoped(link.module_id),
                          visuals=tuple(geometry(item) for item in link.visuals),
                          collisions=tuple(geometry(item) for item in link.collisions))
                  for link in support.links)
    joints = tuple(replace(joint, id=scoped(joint.id), parent_link=scoped(joint.parent_link),
                           child_link=scoped(joint.child_link)) for joint in support.joints)
    face = spec.voxel.module_faces(spec.attachment_face.owner_id)[spec.attachment_face.face_id]
    parent_position = support.mount_face_position(spec.attachment_face)
    twist = quat_from_axis_angle((0.0, 0.0, 1.0), declaration.get("mount_yaw", 0.0))
    flip = quat_from_axis_angle((1.0, 0.0, 0.0), math.pi)
    quaternion = quat_mul(quat_mul(quat_mul(face.local_quat, twist), flip), quat_inv(robot_face.local_quat))
    offset = rotate_vec(quaternion, robot_face.local_pos)
    position = tuple(parent_position[axis] - offset[axis] for axis in range(3))
    parent_link = scoped(support.module_links[(spec.attachment_face.owner_id, face.frame)])
    attachment = PhysicalJoint.from_fixed_connection(
        "base_structure__robot_attachment", parent_link, robot.root_link, (position, quaternion),
    )
    joints = (*joints, attachment)
    meshes = {scoped(key): replace(mesh, name=scoped(mesh.name)) for key, mesh in support.meshes.items()}
    frames = {f"base_structure/{module_id}": RobotFrame(f"base_structure/{module_id}", scoped(link_id))
              for (module_id, _), link_id in support.module_links.items()}
    if (set(link.id for link in links).intersection(link.id for link in robot.links)
            or set(joint.id for joint in joints).intersection(joint.id for joint in robot.joints)
            or meshes.keys() & robot.meshes.keys() or frames.keys() & robot.frames.keys()):
        raise ValueError("Base structure names collide with the imported robot")

    # Rebind existing frames explicitly: their default parent was the imported root.
    mount_frames = {key: replace(value, parent_link_id=value.parent_link_id or robot.root_link)
                    for key, value in robot.mount_frames.items()}
    for reference in spec.mount_faces:
        face = spec.voxel.module_faces(reference.owner_id)[reference.face_id]
        positions = [support.mount_face_position(RobotFace(reference.owner_id, axis))
                     for axis in spec.voxel.module_faces(reference.owner_id)]
        dimensions = [max(point[axis] for point in positions) - min(point[axis] for point in positions)
                      for axis in range(3)]
        tangents = [rotate_vec(face.local_quat, axis) for axis in ((1, 0, 0), (0, 1, 0))]
        size = tuple(sum(abs(tangent[axis]) * dimensions[axis] for axis in range(3)) for tangent in tangents)
        frame_id = f"base_structure/{reference.token()}"
        if frame_id in mount_frames:
            raise ValueError(f"Base structure mount frame '{frame_id}' collides with the imported robot")
        mount_frames[frame_id] = RobotMountFrame(
            frame_id, (support.mount_face_position(reference), face.local_quat), size, scoped(support.root_link),
        )
    exclusions = {frozenset(scoped(link_id) for link_id in pair) for pair in support.excluded_collision_pairs}
    exclusions.add(frozenset((parent_link, robot.root_link)))
    return replace(
        robot, links=(*links, *robot.links), joints=(*joints, *robot.joints),
        root_link=scoped(support.root_link), cell_size_m=support.cell_size_m,
        meshes=MappingProxyType({**robot.meshes, **meshes}),
        module_links=MappingProxyType({**robot.module_links,
                                      **{(scoped(owner), frame): scoped(link_id)
                                         for (owner, frame), link_id in support.module_links.items()}}),
        frames=MappingProxyType({**robot.frames, **frames}), mount_frames=MappingProxyType(mount_frames),
        excluded_collision_pairs=robot.excluded_collision_pairs.union(exclusions), base_structure=spec.voxel,
    )
