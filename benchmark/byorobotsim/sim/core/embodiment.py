"""Load conventional URDF embodiments into the shared physical robot model."""

from __future__ import annotations

from dataclasses import dataclass, replace
from itertools import combinations
import json
import math
import warnings
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping
from xml.etree import ElementTree

import numpy as np
import yaml

from byorobotsim.embodiment_data import embodiment_root, list_available_gripper_profiles, load_gripper_urdf

from .base_structure import compose_base_structure
from .document_validation import load_validated_document, validate_document
from .robot import (
    CompositeRobot,
    ControllerProfile,
    GeometrySpec,
    GripperControl,
    InertialSpec,
    JointControlConfig,
    JointPose,
    MeshAsset,
    PhysicalConfig,
    PhysicalJoint,
    PhysicalLink,
    RobotFrame,
    RobotMountFrame,
    ToolProfile,
)
from .spatial import compose_transform, transform_point
from .types import Quat, RGBA, Transform, Vec3
from .voxel import ToolModule


EMBODIMENT_ROOT = embodiment_root() / "arms"
MeshKey = tuple[Path, tuple[float, float, float]]
VisualMeshParts = tuple[tuple[str, RGBA], ...]


@dataclass(frozen=True)
class EmbodimentSpec:
    """Pair an imported physical robot with its named initial joint positions."""

    id: str
    robot: CompositeRobot
    initial_pose_rad: Mapping[str, float]


def compose_embodiment(spec: EmbodimentSpec, document: Mapping[str, Any]) -> EmbodimentSpec:
    """Compose imported robots with physical tools, rigid base supports, and frames."""
    validate_document(document, schema_name="robot.embodiment.schema.yaml")
    if document["schema_version"] != "7.0" or spec.robot.voxel is not None:
        raise ValueError("Tool composition requires an imported version 7.0 robot")
    robot = spec.robot
    declarations = document.get("end_effectors", [])
    source_joints = {joint.id: joint for joint in robot.joints}
    children: dict[str, list[str]] = {}
    for joint in robot.joints:
        children.setdefault(joint.parent_link, []).append(joint.child_link)
    removed_links: set[str] = set()
    attachments: list[tuple[Mapping[str, Any], str]] = []
    instance_ids: set[str] = set()
    for declaration in declarations:
        instance_id, joint_id = declaration["id"], declaration["replace_joint"]
        if instance_id in instance_ids:
            raise ValueError(f"Duplicate tool instance '{instance_id}'")
        instance_ids.add(instance_id)
        joint = source_joints.get(joint_id)
        if joint is None or joint.type != "fixed":
            raise ValueError(f"Replacement '{joint_id}' must name a fixed source joint")
        subtree: set[str] = set()
        pending = [joint.child_link]
        while pending:
            link_id = pending.pop()
            if link_id in subtree:
                continue
            subtree.add(link_id)
            pending.extend(children.get(link_id, ()))
        if removed_links.intersection(subtree) or joint.parent_link in removed_links:
            raise ValueError("Replacement tool subtrees must not overlap")
        removed_links.update(subtree)
        attachments.append((declaration, joint.parent_link))

    links = [link for link in robot.links if link.id not in removed_links]
    joints = [joint for joint in robot.joints
              if joint.parent_link not in removed_links and joint.child_link not in removed_links]
    retained_joint_ids = {joint.id for joint in joints}
    link_ids = {link.id for link in links}
    frames = {key: frame for key, frame in robot.frames.items() if frame.parent_link_id in link_ids}
    module_links = {key: link_id for key, link_id in robot.module_links.items() if link_id in link_ids}
    cameras = [camera for camera in robot.cameras if camera.parent_link_id in link_ids]
    grippers = {}
    for control_id, control in robot.gripper_controls.items():
        owned = set(control.open_targets) | set(control.closed_targets)
        surviving = owned.intersection(retained_joint_ids)
        if surviving and surviving != owned:
            raise ValueError(f"Replacement would split gripper control '{control_id}'")
        if surviving:
            grippers[control_id] = control
    positions = {key: value for key, value in spec.initial_pose_rad.items() if key in retained_joint_ids}
    exclusions = {pair for pair in robot.excluded_collision_pairs if pair.issubset(link_ids)}
    meshes = dict(robot.meshes)
    for declaration, parent_link in attachments:
        instance_id = declaration["id"]
        pose = declaration["mount_pose"]
        quaternion = tuple(pose["quaternion_wxyz"])
        if not math.isclose(float(np.linalg.norm(quaternion)), 1.0, abs_tol=1e-6, rel_tol=0.0):
            raise ValueError(f"Tool '{instance_id}' mount quaternion must have unit length")
        profile = ToolProfile.from_manifest(declaration["profile"])
        mount_transform = compose_transform(tuple(pose["position_m"]), quaternion, *profile.mount_transform)
        tool_links, tool_joints, tool_module_links, tool_meshes, control, tool_exclusions = profile.instantiate(
            instance_id, mount_transform,
        )
        if link_ids.intersection(link.id for link in tool_links):
            raise ValueError(f"Tool '{instance_id}' link names collide with the source robot")
        attachment = PhysicalJoint.from_fixed_connection(
            f"{instance_id}__attachment", parent_link, instance_id,
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        )
        added_joints = [attachment, *tool_joints]
        added_ids = [joint.id for joint in added_joints]
        if len(set(added_ids)) != len(added_ids) or retained_joint_ids.intersection(added_ids):
            raise ValueError(f"Tool '{instance_id}' joint names collide with the source robot")
        for key, mesh in tool_meshes.items():
            if key in meshes and meshes[key].source_path != mesh.source_path:
                raise ValueError(f"Tool '{instance_id}' mesh name '{key}' collides with the source robot")
        links.extend(tool_links)
        joints.extend(added_joints)
        retained_joint_ids.update(added_ids)
        link_ids.update(link.id for link in tool_links)
        meshes.update(tool_meshes)
        module_links.update(tool_module_links)
        frames.update({f"{instance_id}/{key}": RobotFrame(f"{instance_id}/{key}", link_id)
                       for (_, key), link_id in tool_module_links.items() if key != "root"})
        camera = profile.camera_for(instance_id)
        if camera.id in {item.id for item in cameras}:
            raise ValueError(f"Duplicate tool camera '{camera.id}'")
        cameras.append(camera)
        frame_id = f"{instance_id}/wrist_camera"
        frames[frame_id] = RobotFrame(frame_id, camera.parent_link_id, camera.local_pose)
        exclusions.update(tool_exclusions)
        exclusions.update(frozenset((joint.parent_link, joint.child_link)) for joint in added_joints)
        for joint in tool_joints:
            if joint.type != "fixed":
                lower, upper = joint.control.position_limits or (-math.inf, math.inf)
                positions[joint.id] = max(lower, min(upper, 0.0))
        if control is not None:
            if instance_id in grippers:
                raise ValueError(f"Duplicate gripper control '{instance_id}'")
            grippers[instance_id] = control
            positions.update(control.open_targets)

    positions.update(document.get("initial_pose_rad", {}))
    used_meshes = {geometry.mesh for link in links for geometry in (*link.visuals, *link.collisions)
                   if geometry.mesh is not None}
    composed = replace(
        robot, name=document["id"], links=tuple(links), joints=tuple(joints),
        meshes=MappingProxyType({key: mesh for key, mesh in meshes.items() if key in used_meshes}),
        module_links=MappingProxyType(module_links), frames=MappingProxyType(frames),
        cameras=tuple(cameras), gripper_controls=MappingProxyType(grippers),
        excluded_collision_pairs=frozenset(exclusions),
        mount_frames=MappingProxyType({key: frame for key, frame in robot.mount_frames.items()
                                       if frame.parent_link_id is None or frame.parent_link_id in link_ids}),
    )
    if "base_structure" in document:
        composed = compose_base_structure(composed, document["base_structure"])
    frames = dict(composed.frames)
    link_ids = {link.id for link in composed.links}
    for alias, target in document.get("frame_aliases", {}).items():
        if alias in link_ids:
            raise ValueError(f"Frame alias '{alias}' shadows a physical link")
        if target in composed.frames:
            frames[alias] = replace(composed.frames[target], id=alias)
        elif target in link_ids:
            frames[alias] = RobotFrame(alias, target)
        else:
            raise ValueError(f"Frame alias '{alias}' references unknown frame '{target}'")
    composed = replace(composed, frames=MappingProxyType(frames))
    composed.forward_kinematics(JointPose(positions))
    return EmbodimentSpec(document["id"], composed, MappingProxyType(positions))


def _numbers(text: str | None, count: int, default: tuple[float, ...]) -> tuple[float, ...]:
    """Parse one whitespace-separated numeric attribute with fixed dimensions."""
    values = default if text is None else tuple(float(value) for value in text.split())
    if len(values) != count:
        raise ValueError(f"Expected {count} values, got {len(values)}")
    return values


def _rpy_quaternion(rpy: tuple[float, float, float]) -> Quat:
    """Convert URDF fixed-axis roll, pitch, and yaw to a scalar-first quaternion."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _origin(element: ElementTree.Element | None) -> Transform:
    """Parse an optional URDF origin element into the shared transform layout."""
    if element is None:
        return (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
    position = _numbers(element.get("xyz"), 3, (0.0, 0.0, 0.0))
    rpy = _numbers(element.get("rpy"), 3, (0.0, 0.0, 0.0))
    return position, _rpy_quaternion(rpy)  # type: ignore[arg-type]


def _mesh_asset(
    source: Path,
    name: str,
    scale: tuple[float, float, float],
) -> MeshAsset:
    """Load a URDF mesh and apply its potentially non-uniform scale."""
    asset = MeshAsset.from_file(name, source)
    if scale == (1.0, 1.0, 1.0):
        return replace(asset, name=name)
    vertices = tuple(
        tuple(vertex[axis] * scale[axis] for axis in range(3))
        for vertex in asset.vertices
    )
    return MeshAsset(name, vertices, asset.faces)


def _scene_unit_scale(source: Path) -> float:
    """Return the SI conversion declared by a scene-format mesh asset."""
    if source.suffix.lower() != ".dae":
        return 1.0
    root = ElementTree.parse(source).getroot()
    unit = root.find("{*}asset/{*}unit")
    if unit is None:
        return 1.0
    meter = float(unit.get("meter", "1"))
    if not math.isfinite(meter) or meter <= 0.0:
        raise ValueError(f"COLLADA mesh asset '{source}' has an invalid unit scale")
    return meter


def _mesh_path(filename: str, urdf_root: Path) -> Path:
    """Resolve relative, absolute, file, and local ROS-package mesh references."""
    if filename.startswith("file://"):
        return Path(filename.removeprefix("file://")).resolve(strict=True)
    if filename.startswith("package://"):
        relative = Path(filename.removeprefix("package://"))
        for parent in (urdf_root, *urdf_root.parents):
            candidates = [parent / relative]
            if parent.name == relative.parts[0]:
                candidates.append(parent.joinpath(*relative.parts[1:]))
            for candidate in candidates:
                if candidate.is_file():
                    return candidate.resolve()
        raise FileNotFoundError(f"Cannot resolve URDF mesh '{filename}' from '{urdf_root}'")
    return (urdf_root / filename).resolve(strict=True)


def _geometry(
    element: ElementTree.Element,
    geometry_id: str,
    urdf_root: Path,
    meshes: dict[str, MeshAsset],
    mesh_names: dict[MeshKey, str],
) -> GeometrySpec:
    """Convert one URDF visual or collision geometry into a neutral geometry."""
    geometry = element.find("geometry")
    if geometry is None:
        raise ValueError(f"URDF geometry '{geometry_id}' has no geometry element")
    transform = _origin(element.find("origin"))
    mesh = geometry.find("mesh")
    if mesh is not None:
        filename = mesh.get("filename")
        if not filename:
            raise ValueError(f"URDF geometry '{geometry_id}' has no mesh filename")
        source = _mesh_path(filename, urdf_root)
        scale = _numbers(mesh.get("scale"), 3, (1.0, 1.0, 1.0))
        key = source, scale  # type: ignore[assignment]
        mesh_name = mesh_names.get(key)
        if mesh_name is None:
            mesh_name = f"urdf_mesh_{len(meshes):03d}"
            meshes[mesh_name] = _mesh_asset(source, mesh_name, scale)  # type: ignore[arg-type]
            mesh_names[key] = mesh_name
        return GeometrySpec(geometry_id, "mesh", mesh=mesh_name, transform=transform)
    box = geometry.find("box")
    if box is not None:
        size = _numbers(box.get("size"), 3, ())
        return GeometrySpec(geometry_id, "box", tuple(value * 0.5 for value in size), transform=transform)
    sphere = geometry.find("sphere")
    if sphere is not None:
        return GeometrySpec(geometry_id, "sphere", (float(sphere.get("radius", "0")),), transform=transform)
    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        radius = float(cylinder.get("radius", "0"))
        half_length = float(cylinder.get("length", "0")) * 0.5
        return GeometrySpec(geometry_id, "cylinder", (radius, half_length), transform=transform)
    raise ValueError(f"URDF geometry '{geometry_id}' uses an unsupported shape")


def _visual_mesh_parts(
    source: Path,
    scale: tuple[float, float, float],
    meshes: dict[str, MeshAsset],
    cache: dict[MeshKey, VisualMeshParts],
) -> VisualMeshParts:
    """Split a scene mesh into material-colored, link-local mesh assets."""
    key = source, scale
    cached = cache.get(key)
    if cached is not None:
        return cached

    try:
        import trimesh
    except ImportError as exc:
        raise RuntimeError("Colored embodiment meshes require trimesh") from exc

    scene = trimesh.load(source, force="scene", process=False)
    unit_scale = _scene_unit_scale(source)
    parts: list[tuple[str, RGBA]] = []
    colored_parts: dict[RGBA, tuple[list, list, dict[Vec3, int]]] = {}
    for node_name in scene.graph.nodes_geometry:
        transform, source_name = scene.graph[node_name]
        source_mesh = scene.geometry[source_name]
        mesh = source_mesh.copy()
        mesh.apply_transform(transform)
        vertices = tuple(
            tuple(float(vertex[axis]) * scale[axis] * unit_scale for axis in range(3))
            for vertex in mesh.vertices
        )
        faces = tuple(tuple(int(value) for value in face) for face in mesh.faces)
        if not vertices or not faces:
            continue

        color = getattr(
            getattr(source_mesh.visual, "material", None), "main_color", None,
        )
        if color is None:
            color = getattr(source_mesh.visual, "main_color", None)
        values = () if color is None else tuple(float(value) for value in color)
        if len(values) < 3:
            rgba = (0.7, 0.7, 0.7, 1.0)
        else:
            divisor = 255.0 if max(values) > 1.0 else 1.0
            alpha = values[3] / divisor if len(values) >= 4 else 1.0
            rgba = (
                values[0] / divisor,
                values[1] / divisor,
                values[2] / divisor,
                alpha,
            )
        # Merge material fragments so tiny CAD triangles share a valid mesh.
        combined_vertices, combined_faces, vertex_indices = colored_parts.setdefault(
            rgba, ([], [], {}),
        )
        remapped = []
        for vertex in vertices:
            index = vertex_indices.get(vertex)
            if index is None:
                index = len(combined_vertices)
                vertex_indices[vertex] = index
                combined_vertices.append(vertex)
            remapped.append(index)
        combined_faces.extend(tuple(remapped[index] for index in face) for face in faces)

    for rgba, (vertices, faces, _) in colored_parts.items():
        mesh_name = f"urdf_mesh_{len(meshes):03d}"
        meshes[mesh_name] = MeshAsset(mesh_name, tuple(vertices), tuple(faces))
        parts.append((mesh_name, rgba))

    if not parts:
        raise ValueError(f"Visual mesh asset '{source}' is empty")
    cached = tuple(parts)
    cache[key] = cached
    return cached


def _visual_geometries(
    element: ElementTree.Element,
    geometry_id: str,
    urdf_root: Path,
    meshes: dict[str, MeshAsset],
    mesh_names: dict[MeshKey, str],
    visual_meshes: dict[MeshKey, VisualMeshParts],
) -> tuple[GeometrySpec, ...]:
    """Load one URDF visual while retaining embedded mesh material colors."""
    geometry = element.find("geometry")
    mesh = None if geometry is None else geometry.find("mesh")
    if mesh is None:
        return (_geometry(element, geometry_id, urdf_root, meshes, mesh_names),)

    filename = mesh.get("filename")
    if not filename:
        raise ValueError(f"URDF geometry '{geometry_id}' has no mesh filename")
    source = _mesh_path(filename, urdf_root)
    if source.suffix.lower() not in {".dae", ".glb", ".gltf", ".obj", ".ply"}:
        return (_geometry(element, geometry_id, urdf_root, meshes, mesh_names),)

    scale = _numbers(mesh.get("scale"), 3, (1.0, 1.0, 1.0))
    transform = _origin(element.find("origin"))
    return tuple(
        GeometrySpec(
            f"{geometry_id}_{index}", "mesh", mesh=mesh_name,
            transform=transform, rgba=rgba,
        )
        for index, (mesh_name, rgba) in enumerate(
            _visual_mesh_parts(source, scale, meshes, visual_meshes)  # type: ignore[arg-type]
        )
    )


def _estimated_inertial(
    collisions: tuple[GeometrySpec, ...], meshes: Mapping[str, MeshAsset],
) -> InertialSpec:
    """Estimate a conservative uniform-box inertia when a URDF omits dynamics."""
    points: list[Vec3] = []
    for geometry in collisions:
        if geometry.shape == "mesh" and geometry.mesh is not None:
            points.extend(
                transform_point(*geometry.transform, vertex)
                for vertex in meshes[geometry.mesh].vertices
            )
        elif geometry.shape == "box":
            x, y, z = geometry.size
            points.extend(
                transform_point(*geometry.transform, (sx * x, sy * y, sz * z))
                for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)
            )
        elif geometry.shape == "sphere":
            radius = geometry.size[0]
            points.extend(
                transform_point(*geometry.transform, point)
                for point in ((radius, 0.0, 0.0), (-radius, 0.0, 0.0), (0.0, radius, 0.0), (0.0, -radius, 0.0), (0.0, 0.0, radius), (0.0, 0.0, -radius))
            )
        elif geometry.shape == "cylinder":
            radius, half_length = geometry.size
            points.extend(
                transform_point(*geometry.transform, point)
                for point in ((radius, 0.0, half_length), (-radius, 0.0, half_length), (0.0, radius, -half_length), (0.0, -radius, -half_length))
            )
    if not points:
        return InertialSpec(0.01, (0.0, 0.0, 0.0), (1.0e-5, 0.0, 0.0, 1.0e-5, 0.0, 1.0e-5))
    lower = tuple(min(point[axis] for point in points) for axis in range(3))
    upper = tuple(max(point[axis] for point in points) for axis in range(3))
    size = tuple(max(upper[axis] - lower[axis], 0.01) for axis in range(3))
    center = tuple((lower[axis] + upper[axis]) * 0.5 for axis in range(3))
    mass = max(0.02, min(5.0, size[0] * size[1] * size[2] * 500.0))
    x, y, z = size
    return InertialSpec(
        mass, center,
        (mass * (y * y + z * z) / 12.0, 0.0, 0.0,
         mass * (x * x + z * z) / 12.0, 0.0,
         mass * (x * x + y * y) / 12.0),
    )


def _inertial(
    link: ElementTree.Element,
    collisions: tuple[GeometrySpec, ...],
    meshes: Mapping[str, MeshAsset],
) -> InertialSpec:
    """Load authored URDF inertia or derive one from collision bounds."""
    raw = link.find("inertial")
    if raw is None:
        return _estimated_inertial(collisions, meshes)
    mass_element = raw.find("mass")
    tensor = raw.find("inertia")
    if mass_element is None or tensor is None:
        raise ValueError(f"URDF link '{link.get('name')}' has incomplete inertial data")
    inertia = InertialSpec(
        float(mass_element.get("value", "0")),
        (0.0, 0.0, 0.0),
        tuple(float(tensor.get(key, "0")) for key in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")),  # type: ignore[arg-type]
    )
    return inertia.transformed(_origin(raw.find("origin")))


def _load_links(
    root: ElementTree.Element,
    urdf_root: Path,
    *,
    use_collision_visuals: bool,
) -> tuple[tuple[PhysicalLink, ...], dict[str, MeshAsset]]:
    """Load all URDF links and their geometry into neutral physical records."""
    meshes: dict[str, MeshAsset] = {}
    mesh_names: dict[MeshKey, str] = {}
    visual_meshes: dict[MeshKey, VisualMeshParts] = {}
    # URDFs may define a shared named material inside a link's first visual.
    materials = {
        item.get("name"): item for item in root.iter("material")
        if item.get("name") and item.find("color") is not None
    }
    links: list[PhysicalLink] = []
    for raw_link in root.findall("link"):
        link_id = raw_link.get("name")
        if not link_id:
            raise ValueError("URDF links must have names")
        collisions = tuple(
            _geometry(item, f"{link_id}_collision_{index}", urdf_root, meshes, mesh_names)
            for index, item in enumerate(raw_link.findall("collision"))
        )
        if use_collision_visuals:
            visuals = tuple(
                replace(item, id=f"{link_id}_visual_{index}", rgba=(0.82, 0.84, 0.88, 1.0))
                for index, item in enumerate(collisions)
            )
        else:
            def colored_visual(item: ElementTree.Element, index: int) -> tuple[GeometrySpec, ...]:
                """Apply inline or named URDF colors over embedded mesh materials."""
                geometries = _visual_geometries(
                    item, f"{link_id}_visual_{index}", urdf_root, meshes,
                    mesh_names, visual_meshes,
                )
                material = item.find("material")
                if material is None:
                    return geometries
                color = material.find("color")
                if color is None and material.get("name") in materials:
                    color = materials[material.get("name")].find("color")
                if color is None:
                    return geometries
                rgba = _numbers(color.get("rgba"), 4, (0.7, 0.7, 0.7, 1.0))
                return tuple(replace(geometry, rgba=rgba) for geometry in geometries)

            visuals = tuple(
                geometry
                for index, item in enumerate(raw_link.findall("visual"))
                for geometry in colored_visual(item, index)
            )
        links.append(PhysicalLink(
            link_id, link_id, "root", _inertial(raw_link, collisions, meshes),
            visuals, collisions,
        ))
    return tuple(links), meshes


def _load_joints(
    root: ElementTree.Element, controllable: frozenset[str],
) -> tuple[PhysicalJoint, ...]:
    """Load the supported URDF joint graph with shared controller defaults."""
    defaults = PhysicalConfig.from_file().joint_control
    joints: list[PhysicalJoint] = []
    for raw in root.findall("joint"):
        joint_id = raw.get("name")
        kind = raw.get("type")
        if not joint_id or kind not in {"fixed", "revolute", "continuous", "prismatic"}:
            raise ValueError(f"Unsupported URDF joint '{joint_id}' of type '{kind}'")
        parent = raw.find("parent")
        child = raw.find("child")
        if parent is None or child is None or not parent.get("link") or not child.get("link"):
            raise ValueError(f"URDF joint '{joint_id}' must name parent and child links")
        if kind == "fixed":
            control = JointControlConfig()
        else:
            limit = raw.find("limit")
            if limit is None and kind != "continuous":
                raise ValueError(f"URDF joint '{joint_id}' requires limits")
            limits = None if kind == "continuous" else (
                float(limit.get("lower", "0")), float(limit.get("upper", "0")),
            )
            effort = defaults.max_effort
            if limit is not None and limit.get("effort") is not None:
                effort = min(effort, float(limit.get("effort", "0")))
            dynamics = raw.find("dynamics")
            damping = defaults.damping if dynamics is None else float(dynamics.get("damping", defaults.damping))
            control = JointControlConfig(
                coordinate_type="linear" if kind == "prismatic" else "angular",
                damping=damping, frictionloss=defaults.frictionloss,
                armature=defaults.armature, position_limits=limits,
                max_effort=effort, kp=defaults.kp, kd=defaults.kd,
            )
        if controllable and kind != "fixed" and joint_id not in controllable:
            raise ValueError(
                f"Movable URDF joint '{joint_id}' is missing from controllable_joints"
            )
        axis = _numbers(
            None if raw.find("axis") is None else raw.find("axis").get("xyz"),
            3, (1.0, 0.0, 0.0),
        )
        joints.append(PhysicalJoint(
            joint_id, parent.get("link"), child.get("link"),
            "revolute" if kind == "continuous" else kind,
            _origin(raw.find("origin")), axis, control,  # type: ignore[arg-type]
        ))
    return tuple(joints)


def _collision_exclusions(
    joints: tuple[PhysicalJoint, ...], srdf_path: Path | None,
) -> frozenset[frozenset[str]]:
    """Combine adjacent-link and optional SRDF self-collision exclusions."""
    pairs = {frozenset((joint.parent_link, joint.child_link)) for joint in joints}
    if srdf_path is not None:
        root = ElementTree.parse(srdf_path).getroot()
        link_ids = {link for joint in joints for link in (joint.parent_link, joint.child_link)}
        unknown = {
            item.get(key, "") for item in root.findall("disable_collisions")
            for key in ("link1", "link2") if item.get(key, "") not in link_ids
        }
        if unknown:
            warnings.warn(
                f"Ignoring SRDF collision exclusions in '{srdf_path}' for unknown links: "
                + ", ".join(sorted(unknown)), stacklevel=2,
            )
        pairs.update(
            frozenset((item.get("link1", ""), item.get("link2", "")))
            for item in root.findall("disable_collisions")
            if item.get("link1") in link_ids and item.get("link2") in link_ids
        )
    return frozenset(pair for pair in pairs if len(pair) == 2 and "" not in pair)


def load_urdf_gripper(profile_id: str, module: ToolModule, config: PhysicalConfig) -> tuple[
    list[PhysicalLink], list[PhysicalJoint], dict[tuple[str, str], str],
    dict[str, MeshAsset], GripperControl, frozenset[frozenset[str]],
]:
    """Resolve an installed URDF gripper as a namespaced modular end effector."""
    from .faces import face_quat, normal_vec, opposite_face_normal
    from .spatial import compose_transform, quat_from_axis_angle, quat_mul, rotate_vec

    if profile_id not in list_available_gripper_profiles():
        raise ValueError(f"Unknown gripper profile '{profile_id}'")
    root = embodiment_root() / "grippers" / profile_id
    urdf_path = root / "gripper.urdf"
    if not urdf_path.is_file():
        raise ValueError(f"Gripper profile '{profile_id}' has no URDF")
    document = json.loads((root / "config.json").read_text(encoding="utf-8"))
    xml_root = load_gripper_urdf(profile_id)
    source_links, source_meshes = _load_links(xml_root, root, use_collision_visuals=False)

    def valid_inertia(link: PhysicalLink) -> PhysicalLink:
        """Replace URDF tensors that violate rigid-body inertia constraints."""
        ixx, ixy, ixz, iyy, iyz, izz = link.inertial.inertia_kg_m2
        tensor = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))
        moments = np.linalg.eigvalsh(tensor)
        if moments[0] > 0 and moments[0] + moments[1] >= moments[2] - 1e-12:
            return link
        return replace(link, inertial=_estimated_inertial(link.collisions, source_meshes))

    source_links = tuple(valid_inertia(link) for link in source_links)
    source_joints = _load_joints(xml_root, frozenset())
    root_links = {link.id for link in source_links} - {joint.child_link for joint in source_joints}
    if len(root_links) != 1 or len(source_joints) != len(source_links) - 1:
        raise ValueError(f"Gripper profile '{profile_id}' must describe one rooted articulation tree")
    root_link = next(iter(root_links))
    fixed_poses = {root_link: ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))}
    for joint in CompositeRobot._orient_joint_tree(root_link, list(source_joints)):
        if joint.type == "fixed" and joint.parent_link in fixed_poses:
            fixed_poses[joint.child_link] = compose_transform(*fixed_poses[joint.parent_link], *joint.origin)

    # These dataset URDFs already express the approach axis as +Z in the world
    # root. Preserve their internal rotations and seat the fixed base geometry
    # on the module face, including small CAD lips below the authored origin.
    base_heights = []
    for link in source_links:
        if link.id not in fixed_poses:
            continue
        for geometry in link.visuals:
            if geometry.mesh is None:
                continue
            pose = compose_transform(*fixed_poses[link.id], *geometry.transform)
            base_heights.extend(transform_point(*pose, vertex)[2]
                                for vertex in source_meshes[geometry.mesh].vertices)
    if not base_heights:
        raise ValueError(f"Gripper profile '{profile_id}' requires a mesh-backed fixed mounting base")
    base_height = min(base_heights)

    def scoped(name: str) -> str:
        """Keep gripper link, joint, geometry, and mesh names unique in the robot."""
        return f"{module.module_id}__{name}"

    def scope_geometry(geometry: GeometrySpec) -> GeometrySpec:
        """Replace the identifiers used by robot geometry and mesh tables."""
        return replace(geometry, id=scoped(geometry.id),
                       mesh=scoped(geometry.mesh) if geometry.mesh else None)

    links = [replace(link, id=scoped(link.id), module_id=module.module_id,
                     visuals=tuple(map(scope_geometry, link.visuals)),
                     collisions=tuple(map(scope_geometry, link.collisions)))
             for link in source_links]
    meshes = {scoped(name): replace(mesh, name=scoped(name)) for name, mesh in source_meshes.items()}
    anchor = PhysicalLink(module.module_id, module.module_id, "root",
                          InertialSpec(0.0001, (0.0, 0.0, 0.0),
                                       (1e-9, 0.0, 0.0, 1e-9, 0.0, 1e-9)), (), ())
    alignment = face_quat(opposite_face_normal(module.mount_face))
    twist = quat_from_axis_angle((0.0, 0.0, 1.0), -math.radians(module.mount_twist_deg))
    orientation = quat_mul(alignment, twist)
    base_offset = rotate_vec(orientation, (0.0, 0.0, base_height))
    position = tuple(5.0 * config.cell_size_m * normal - offset
                     for normal, offset in zip(normal_vec(module.mount_face), base_offset))
    mount = PhysicalJoint.from_fixed_connection(
        scoped("mount"), anchor.id, scoped(root_link), (position, orientation),
    )
    joints = [mount, *(replace(joint, id=scoped(joint.id),
                                parent_link=scoped(joint.parent_link), child_link=scoped(joint.child_link))
                       for joint in source_joints)]
    movable = {joint.id: joint for joint in source_joints if joint.type != "fixed"}
    open_targets = dict(document["open"])
    closed_targets = dict(document["close"])
    for raw_joint in xml_root.findall("joint"):
        mimic = raw_joint.find("mimic")
        if mimic is None:
            continue
        joint_id, source_id = raw_joint.get("name"), mimic.get("joint")
        if source_id not in open_targets or source_id not in closed_targets:
            continue
        multiplier = float(mimic.get("multiplier", "1"))
        offset = float(mimic.get("offset", "0"))
        open_targets[joint_id] = float(open_targets[source_id]) * multiplier + offset
        closed_targets[joint_id] = float(closed_targets[source_id]) * multiplier + offset
    if open_targets.keys() != closed_targets.keys() or not open_targets.keys() <= movable.keys():
        raise ValueError(f"Gripper profile '{profile_id}' has invalid open/close joint targets")
    for joint_id in open_targets:
        limits = movable[joint_id].control.position_limits
        if limits is None:
            continue
        open_targets[joint_id] = min(max(float(open_targets[joint_id]), limits[0]), limits[1])
        closed_targets[joint_id] = min(max(float(closed_targets[joint_id]), limits[0]), limits[1])
    control = GripperControl(module.module_id,
                             MappingProxyType({scoped(key): float(value) for key, value in open_targets.items()}),
                             MappingProxyType({scoped(key): float(value) for key, value in closed_targets.items()}))
    exclusions = frozenset(frozenset((scoped(first), scoped(second)))
                           for first, second in combinations((link.id for link in source_links), 2))
    module_links = {(module.module_id, "root"): anchor.id}
    # Include the rigid base in the normal exclusions for connected modules.
    module_links.update({(module.module_id, link_id): scoped(link_id) for link_id in fixed_poses})
    return [anchor, *links], joints, module_links, meshes, control, exclusions


def load_embodiment(
    embodiment_id: str | Path, root: str | Path = EMBODIMENT_ROOT,
) -> EmbodimentSpec:
    """Import an installed arm, asset directory, config.yml, or standalone URDF.

    Dataset config metadata supplies gains, home positions, tool frames, and grippers;
    the URDF supplies topology, limits, geometry, and the base mounting footprint.
    Standalone URDFs default to limit-clamped zero positions and independent joints.
    """
    source = Path(embodiment_id)
    if not source.exists():
        source = Path(root) / source
        if not source.exists() and Path(embodiment_id).name == str(embodiment_id):
            matches = [path for path in Path(root).iterdir() if path.name.casefold() == str(embodiment_id).casefold()]
            if len(matches) == 1:
                source = matches[0]
    source = source.resolve()
    config: dict = {}
    if source.is_dir():
        config_path = source / "config.yml"
        if config_path.is_file():
            source = config_path
        else:
            candidates = sorted(source.glob("*.urdf"))
            if len(candidates) != 1:
                raise ValueError(f"Expected config.yml or exactly one URDF in '{source}'")
            source = candidates[0]
    if source.suffix in {".yaml", ".yml"}:
        config = yaml.safe_load(source.read_text(encoding="utf-8"))
        if isinstance(config, dict) and ("source" in config or config.get("schema_version") == "7.0"):
            document = load_validated_document(source, schema_name="robot.embodiment.schema.yaml")
            declaration = document["source"]
            base = declaration.get("embodiment")
            if base is None:
                base = (source.parent / declaration["urdf_path"]).resolve()
            return compose_embodiment(load_embodiment(base, root), document)
        if not isinstance(config, dict) or not isinstance(config.get("urdf_path"), str):
            raise ValueError(f"Embodiment config '{source}' requires urdf_path")
        urdf_path = (source.parent / config["urdf_path"]).resolve()
    else:
        urdf_path = source
    if urdf_path.suffix.lower() != ".urdf":
        raise ValueError(f"Expected a URDF or embodiment config: '{source}'")
    name = source.parent.name if config else urdf_path.stem
    xml_root = ElementTree.parse(urdf_path).getroot()
    links, meshes = _load_links(xml_root, urdf_path.parent, use_collision_visuals=False)
    joints = _load_joints(xml_root, frozenset())
    link_ids = {link.id for link in links}
    if len(link_ids) != len(links) or len({joint.id for joint in joints}) != len(joints):
        raise ValueError("URDF link and joint names must be unique")
    if any(j.parent_link not in link_ids or j.child_link not in link_ids for j in joints):
        raise ValueError("URDF joints reference unknown links")
    roots = link_ids - {joint.child_link for joint in joints}
    if len(roots) != 1 or len(joints) != len(links) - 1:
        raise ValueError("Embodiment URDF must describe one rooted articulation tree")
    root_link = roots.pop()
    joints = tuple(CompositeRobot._orient_joint_tree(root_link, list(joints)))
    movable = {joint.id: joint for joint in joints if joint.type != "fixed"}
    initial_pose = {}
    for joint_id, joint in movable.items():
        limits = joint.control.position_limits
        initial_pose[joint_id] = 0.0 if limits is None else max(limits[0], min(limits[1], 0.0))
    for names, positions in zip(config.get("arm_joints_name", []), config.get("homestate", []), strict=True):
        for joint_id, position in zip(names, positions, strict=True):
            if joint_id not in movable:
                raise ValueError(f"Unknown home-position joint '{joint_id}'")
            initial_pose[joint_id] = float(position)
    frames = {}
    for index, link_id in enumerate(dict.fromkeys(config.get("move_group", []))):
        if link_id not in link_ids:
            raise ValueError(f"Unknown end-effector link '{link_id}'")
        frame_id = "tool" if index == 0 else f"tool_{index + 1}"
        frames[frame_id] = RobotFrame(frame_id, link_id)
    grippers = {}
    for declaration in config.get("gripper_name", []):
        base = declaration["base"]
        if base in grippers:
            continue
        bindings = [(base, 1.0, 0.0), *declaration.get("mimic", [])]
        if base not in movable or movable[base].control.position_limits is None:
            raise ValueError(f"Gripper base '{base}' requires a bounded movable joint")
        lower, upper = movable[base].control.position_limits
        closed, opened = sorted((lower, upper), key=abs)
        open_targets, closed_targets = {}, {}
        for joint_id, multiplier, offset in bindings:
            if joint_id not in movable:
                raise ValueError(f"Unknown gripper joint '{joint_id}'")
            open_targets[joint_id] = opened * float(multiplier) + float(offset)
            closed_targets[joint_id] = closed * float(multiplier) + float(offset)
        grippers[base] = GripperControl(base, MappingProxyType(open_targets), MappingProxyType(closed_targets))
        initial_pose.update(open_targets)
    for joint_id, value in initial_pose.items():
        limits = movable[joint_id].control.position_limits
        if not math.isfinite(value) or (limits is not None and not limits[0] <= value <= limits[1]):
            raise ValueError(f"Initial position for '{joint_id}' is outside its URDF limits")
    # A conservative footprint centered on the URDF base origin must fit the surface.
    base_link = next(link for link in links if link.id == root_link)
    points = []
    for geometry in base_link.collisions or base_link.visuals:
        if geometry.mesh is not None:
            vertices = meshes[geometry.mesh].vertices
        elif geometry.shape == "box":
            x, y, z = geometry.size
            vertices = [(sx * x, sy * y, sz * z) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        elif geometry.shape in {"cylinder", "sphere"}:
            radius = geometry.size[0]
            height = radius if geometry.shape == "sphere" else geometry.size[1]
            vertices = [(sx * radius, sy * radius, sz * height) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        else:
            continue
        points.extend(transform_point(*geometry.transform, vertex) for vertex in vertices)
    footprint = tuple(max(0.01, 2 * max((abs(point[axis]) for point in points), default=0.05)) for axis in range(2))
    mount_frames = {"base": RobotMountFrame("base", ((0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0)), footprint)}
    srdf = config.get("srdf_path")
    srdf_path = source.parent / srdf if srdf else urdf_path.with_suffix(".srdf")
    exclusions = _collision_exclusions(joints, srdf_path if srdf_path.is_file() else None)
    defaults = PhysicalConfig.from_file()

    def controller_profile(prefix: str, fallback: ControllerProfile) -> ControllerProfile:
        """Read configured PD gains, accepting the dataset's legacy stiffness spelling."""
        kp = float(config.get(f"{prefix}_stiffness", config.get(f"{prefix}_stiffnes", fallback.kp)))
        kd = float(config.get(f"{prefix}_damping", fallback.kd))
        if not all(math.isfinite(value) and value >= 0.0 for value in (kp, kd)):
            raise ValueError(f"Embodiment '{name}' requires finite, nonnegative {prefix} gains")
        return ControllerProfile(kp, kd)

    controller = controller_profile("joint", defaults.controller)
    gripper_controller = controller_profile("gripper", controller)
    gripper_joints = {joint_id for gripper in grippers.values() for joint_id in gripper.open_targets}
    joints = tuple(
        replace(joint, control=replace(
            joint.control,
            kp=gripper_controller.kp if joint.id in gripper_joints else controller.kp,
            kd=gripper_controller.kd if joint.id in gripper_joints else controller.kd,
        )) if joint.type != "fixed" else joint
        for joint in joints
    )
    robot = CompositeRobot(
        name, None, 0.0, links, joints, MappingProxyType(meshes), root_link,
        MappingProxyType({}), exclusions,
        controller, (),
        MappingProxyType(grippers), MappingProxyType(frames), MappingProxyType(mount_frames),
    )
    robot.forward_kinematics(JointPose(initial_pose))
    return EmbodimentSpec(name, robot, MappingProxyType(initial_pose))


__all__ = ["EMBODIMENT_ROOT", "EmbodimentSpec", "compose_embodiment", "load_embodiment"]
