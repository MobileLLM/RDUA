"""Backend-authoritative modular robot analysis and renderer-neutral scene projection."""

from __future__ import annotations

import json
from collections import OrderedDict
from pathlib import Path
from typing import Any, Mapping

import yaml
from jsonschema import Draft202012Validator

from .core import CompositeRobot, JointPose, RobotSpec
from .core.faces import face_outward_normal, parse_face_ref
from .core.robot import EMBODIMENT_ROOT, GeometrySpec, MeshAsset
from byorobotsim.tool_data import TOOL_ROOT
from .core.spatial import compose_transform
from .core.voxel import ArmModule, ToolModule, JointModule


_ROBOT_CACHE: OrderedDict[str, tuple[RobotSpec, CompositeRobot]] = OrderedDict()
_ROBOT_CACHE_LIMIT = 24


def _package_root(root: Path) -> Path:
    """Return the BYORobotSim package directory for a repository or package root."""
    candidate = root / "byorobotsim"
    return candidate if candidate.is_dir() else root


def _pointer(parts: list[Any]) -> str:
    """Return a JSON Pointer for a sequence of object keys and array indexes."""
    return "" if not parts else "/" + "/".join(str(part).replace("~", "~0").replace("/", "~1") for part in parts)


def _diagnostic(
    code: str,
    message: str,
    path: str = "",
    *,
    stage: str,
    severity: str = "error",
    entity_id: str | None = None,
    related: list[str] | None = None,
    details: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Create one editor diagnostic with stable provenance and optional metadata."""
    result: dict[str, Any] = {
        "severity": severity,
        "stage": stage,
        "code": code,
        "message": message,
        "jsonPointer": path,
    }
    if entity_id:
        result["entityId"] = entity_id
    if related:
        result["relatedPointers"] = related
    if details:
        result["details"] = dict(details)
    return result


def _schema_diagnostics(root: Path, document: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Validate one document against its schema and return every failure."""
    schema = yaml.safe_load((_package_root(root) / "schemas" / "robot.embodiment.schema.yaml").read_text(encoding="utf-8"))
    errors = sorted(Draft202012Validator(schema).iter_errors(document), key=lambda item: list(item.absolute_path))
    return [_diagnostic("schema_validation", error.message, _pointer(list(error.absolute_path)), stage="schema") for error in errors]


def _module_pointer(document: Mapping[str, Any], module_id: str) -> str:
    """Resolve a robot module ID to its declaration pointer when present."""
    for index, module in enumerate(document.get("modules", ())):
        if isinstance(module, Mapping) and str(module.get("id", "")) == module_id:
            return f"/modules/{index}"
    return "/modules"


def _voxel_diagnostics(document: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Aggregate topology errors before constructing the immutable voxel robot."""
    diagnostics: list[dict[str, Any]] = []
    modules: dict[str, ArmModule | JointModule | ToolModule] = {}
    children: set[str] = set()
    outgoing: dict[str, int] = {}
    incoming: dict[str, int] = {}
    valid_edges: list[tuple[str, str]] = []
    used_ports: set[tuple[str, str]] = set()

    for index, raw in enumerate(document.get("modules", ())):
        if not isinstance(raw, Mapping):
            continue
        module_id = str(raw.get("id", ""))
        if module_id in modules:
            diagnostics.append(_diagnostic("duplicate_module_id", f"Duplicate module ID '{module_id}'.", f"/modules/{index}/id", stage="voxel", entity_id=module_id))
            continue
        try:
            if raw["type"] == "arm":
                cube_size = float(raw.get("size", 10.0))
                module = ArmModule(module_id, tuple(value * cube_size for value in raw["size_units"]), cube_size)
            elif raw["type"] == "joint":
                module = JointModule(module_id, str(raw["rotation_face"]), str(raw["profile"]))
            else:
                module = ToolModule(
                    module_id,
                    str(raw["profile"]),
                    str(raw["mount_face"]),
                    float(raw.get("mount_twist_deg", 0.0)),
                )
        except Exception as error:
            diagnostics.append(_diagnostic("invalid_voxel_module", str(error), f"/modules/{index}", stage="voxel", entity_id=module_id))
            continue
        modules[module_id] = module
        outgoing[module_id] = 0
        incoming[module_id] = 0

    for index, raw in enumerate(document.get("connections", ())):
        if not isinstance(raw, Mapping):
            continue
        tokens = (("a", str(raw.get("a", ""))), ("b", str(raw.get("b", ""))))
        faces: dict[str, Any] = {}
        for field, token in tokens:
            try:
                reference = parse_face_ref(token, modules)
                faces[field] = (reference, modules[reference.owner_id].mount_faces()[reference.face_id])
            except Exception as error:
                diagnostics.append(_diagnostic("invalid_voxel_face", str(error), f"/connections/{index}/{field}", stage="voxel"))
        if len(faces) != 2:
            continue
        left, left_face = faces["a"]
        right, right_face = faces["b"]
        if left.owner_id == right.owner_id:
            diagnostics.append(_diagnostic("self_connection", "A module cannot connect to itself.", f"/connections/{index}", stage="voxel", entity_id=left.owner_id))
            continue
        port_keys = ((left.owner_id, left.face_id), (right.owner_id, right.face_id))
        occupied = next((key for key in port_keys if key in used_ports), None)
        if occupied is not None:
            diagnostics.append(_diagnostic("occupied_voxel_face", f"Face '{occupied[0]}:{occupied[1]}' already has a connection.", f"/connections/{index}", stage="voxel", entity_id=occupied[0]))
            continue
        if sum(first * second for first, second in zip(face_outward_normal(left_face), face_outward_normal(right_face), strict=True)) > -0.999:
            diagnostics.append(_diagnostic("non_opposing_faces", f"Connection '{raw.get('a')}' → '{raw.get('b')}' must use opposing faces.", f"/connections/{index}", stage="voxel"))
            continue
        if right.owner_id in children:
            diagnostics.append(_diagnostic("multiple_module_parents", f"Module '{right.owner_id}' already has an incoming connection.", f"/connections/{index}/b", stage="voxel", entity_id=right.owner_id))
            continue
        children.add(right.owner_id)
        used_ports.update(port_keys)
        outgoing[left.owner_id] += 1
        incoming[right.owner_id] += 1
        valid_edges.append((left.owner_id, right.owner_id))

    for module_id, module in modules.items():
        if isinstance(module, ToolModule) and (incoming[module_id] != 1 or outgoing[module_id] != 0):
            diagnostics.append(_diagnostic("tool_not_terminal", f"Tool '{module_id}' must have exactly one incoming connection and no outgoing connections.", _module_pointer(document, module_id), stage="voxel", entity_id=module_id))

    roots = sorted(set(modules) - children)
    if len(roots) != 1:
        diagnostics.append(_diagnostic("invalid_voxel_root", f"Voxel robot must have one connected root; found {roots}.", "/connections", stage="voxel"))
    declared_root = document.get("root_module")
    if declared_root is not None and str(declared_root) not in modules:
        diagnostics.append(_diagnostic("unknown_root_module", f"Root module '{declared_root}' is not declared.", "/root_module", stage="voxel"))
    if len(roots) == 1:
        reachable = {roots[0]}
        while True:
            additions = {child for parent, child in valid_edges if parent in reachable}
            if additions <= reachable:
                break
            reachable.update(additions)
        if reachable != set(modules):
            diagnostics.append(_diagnostic("disconnected_voxel_topology", f"Disconnected or cyclic modules: {sorted(set(modules) - reachable)}.", "/connections", stage="voxel"))
    return diagnostics


def _pose(robot: CompositeRobot, defaults: Mapping[str, Any]) -> JointPose:
    """Build the complete effective simulator pose from defaults and overrides."""
    values = dict(robot.joint_pose_zero().positions_rad)
    values.update({str(key): float(value) for key, value in defaults.items()})
    return JointPose(values)


def _resolve_robot(robot_id: str, document: Mapping[str, Any]) -> tuple[RobotSpec, CompositeRobot]:
    """Reuse immutable parsed robots within a warm editor worker."""
    key = f"{robot_id}:{json.dumps(document, sort_keys=True, separators=(',', ':'))}"
    cached = _ROBOT_CACHE.pop(key, None)
    if cached is not None:
        _ROBOT_CACHE[key] = cached
        return cached
    spec = RobotSpec.from_spec(robot_id, document)
    resolved = (spec, CompositeRobot.from_spec(spec))
    _ROBOT_CACHE[key] = resolved
    while len(_ROBOT_CACHE) > _ROBOT_CACHE_LIMIT:
        _ROBOT_CACHE.popitem(last=False)
    return resolved


def _mesh_path(asset: MeshAsset | None) -> str | None:
    """Return an embodiment-relative browser path for one resolved mesh asset."""
    if asset is None or asset.source_path is None:
        return None
    try:
        return asset.source_path.resolve().relative_to(EMBODIMENT_ROOT).as_posix()
    except ValueError:
        try:
            return "tools/" + asset.source_path.resolve().relative_to(TOOL_ROOT).as_posix()
        except ValueError:
            return None


def _texture_path(path: Path | None) -> str | None:
    """Return an editor texture route relative to the repository texture library."""
    if path is None:
        return None
    package_root = Path(__file__).resolve().parents[1]
    texture_root = package_root / "assets" / "textures"
    if not texture_root.is_dir():
        texture_root = package_root.parent / "assets" / "textures"
    try:
        return path.resolve().relative_to(texture_root).as_posix()
    except ValueError:
        return None


def _geometry_node(
    geometry: GeometrySpec,
    transform: tuple[tuple[float, float, float], tuple[float, float, float, float]],
    *,
    node_id: str,
    owner_id: str,
    meshes: Mapping[str, MeshAsset] | None = None,
) -> dict[str, Any]:
    """Serialize one resolved core visual geometry for the browser renderer."""
    position, quaternion = transform
    node: dict[str, Any] = {
        "id": node_id,
        "kind": "box" if geometry.shape == "box" else "mesh",
        "ownerId": owner_id,
        "ownerKind": "module",
        "position_m": list(position),
        "quaternion_wxyz": list(quaternion),
        "color_rgba": list(geometry.rgba),
        "label": owner_id,
    }
    if geometry.shape == "box":
        node["size_m"] = [2.0 * value for value in geometry.size]
        texture_path = _texture_path(geometry.texture_path)
        if texture_path is not None:
            node["texturePath"] = texture_path
            node["textureRepeat"] = list(geometry.texture_repeat)
    else:
        asset = (meshes or {}).get(geometry.mesh or "")
        node["meshPath"] = _mesh_path(asset)
        node["meshScale"] = [asset.source_unit_scale] * 3 if asset is not None else [1.0] * 3
        node["fallbackSize_m"] = [0.1, 0.1, 0.1]
    return node


def _robot_scene(
    robot: CompositeRobot,
    pose: JointPose,
    default_pose: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Project robot visuals and their backend-derived kinematic render hierarchy."""
    transforms = robot.forward_kinematics(pose)
    nodes: list[dict[str, Any]] = []
    joint_by_child = {joint.child_link: joint for joint in robot.joints}
    links: list[dict[str, Any]] = []
    kinematic_id = f"robot:{robot.name}"
    for link in robot.links:
        parent_joint = joint_by_child.get(link.id)
        link_data: dict[str, Any] = {"id": link.id}
        if parent_joint is not None:
            link_data.update({
                "parentLinkId": parent_joint.parent_link,
                "position_m": list(parent_joint.origin[0]),
                "quaternion_wxyz": list(parent_joint.origin[1]),
            })
            if parent_joint.type in ("revolute", "prismatic"):
                link_data["joint"] = {
                    "id": parent_joint.id,
                    "type": parent_joint.type,
                    "axis": list(parent_joint.axis),
                }
        links.append(link_data)
        for geometry in link.visuals:
            world = compose_transform(*transforms[link.id], *geometry.transform)
            node = _geometry_node(
                geometry, world, node_id=geometry.id, owner_id=link.module_id,
                meshes=robot.meshes,
            )
            node.update({
                "kinematicId": kinematic_id,
                "kinematicLinkId": link.id,
                "localPosition_m": list(geometry.transform[0]),
                "localQuaternion_wxyz": list(geometry.transform[1]),
            })
            nodes.append(node)
    return {
        "version": 1,
        "nodes": nodes,
        "regions": [],
        "kinematics": [{
            "id": kinematic_id,
            "rootLinkId": robot.root_link,
            "rootPosition_m": [0.0, 0.0, 0.0],
            "rootQuaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
            "defaultJointPositionsRad": dict(_pose(robot, default_pose or {}).positions_rad),
            "links": links,
        }],
    }


def _collision_diagnostics(robot: CompositeRobot, pose: JointPose, document: Mapping[str, Any], *, severity: str) -> list[dict[str, Any]]:
    """Convert every core self-collision contact into a linked editor diagnostic."""
    link_modules = {link.id: link.module_id for link in robot.links}
    try:
        report = robot.check_collisions(pose)
    except RuntimeError as error:
        return [_diagnostic("collision_check_unavailable", str(error), "/initial_pose_rad", stage="collision", severity="warning")]
    diagnostics: list[dict[str, Any]] = []
    for contact in report.contacts:
        left_module = link_modules.get(contact.link_a, contact.link_a)
        right_module = link_modules.get(contact.link_b, contact.link_b)
        left_pointer = _module_pointer(document, left_module)
        right_pointer = _module_pointer(document, right_module)
        diagnostics.append(_diagnostic(
            "self_collision",
            f"Self-collision: collision geometry for '{left_module}' overlaps "
            f"'{right_module}' by {contact.penetration_depth_m * 1000:.1f} mm.",
            left_pointer,
            stage="collision",
            severity=severity,
            entity_id=left_module,
            related=[right_pointer],
            details={
                "otherEntityId": right_module,
                "linkA": contact.link_a,
                "geometryA": contact.geometry_a,
                "linkB": contact.link_b,
                "geometryB": contact.geometry_b,
                "penetrationDepthM": contact.penetration_depth_m,
                "positionM": contact.position_m,
                "normal": contact.normal,
            },
        ))
    return diagnostics


def analyze_robot(
    root: Path,
    robot_id: str,
    document: Mapping[str, Any],
    *,
    include_collisions: bool = False,
) -> dict[str, Any]:
    """Return authoritative diagnostics and a renderer-neutral scene for a modular robot."""
    diagnostics = _schema_diagnostics(root, document)
    if not diagnostics:
        if document["schema_version"] == "6.0":
            diagnostics = _voxel_diagnostics(document)
        else:
            diagnostics.append(_diagnostic(
                "unsupported_robot_format", "Imported robot embodiments are read-only in the Robot Editor.",
                "/schema_version", stage="schema",
            ))
    result: dict[str, Any] = {"valid": False, "diagnostics": diagnostics, "scene": None}
    if diagnostics:
        return result
    try:
        spec, robot = _resolve_robot(robot_id, document)
        pose = _pose(robot, spec.initial_pose_rad)
        result["scene"] = _robot_scene(robot, pose, default_pose=spec.initial_pose_rad)
        if include_collisions:
            diagnostics.extend(_collision_diagnostics(robot, pose, document, severity="error"))
    except Exception as error:
        diagnostics.append(_diagnostic("robot_parser_error", str(error), "", stage="composite"))
    result["valid"] = not any(item["severity"] == "error" for item in diagnostics)
    return result


__all__ = ["analyze_robot"]
