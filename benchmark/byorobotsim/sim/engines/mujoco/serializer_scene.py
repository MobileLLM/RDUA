"""Translate a robot and workspace into one complete MuJoCo scene."""

from __future__ import annotations

from copy import deepcopy
from html import escape
import math
from pathlib import Path
from typing import Iterable
from xml.etree import ElementTree

from ...core.spatial import compose_transform, rotate_vec
from ...core.mount import resolve_robot_attachments
from ...core import (
    CompositeRobot,
    RobotMount,
    primary_robot_mount,
    resolve_robot_mount,
)
from ...core.robot import GeometrySpec, InertialSpec, MeshAsset
from ...core.camera import CameraSpec
from ...core.workspace import (
    ArticulatedAsset,
    ArticulatedJoint,
    ArticulatedLink,
    UrdfAsset,
    InfiniteGround,
    NormalizedObjectAsset,
    Workspace,
    WorkspaceArticulation,
    WorkspaceFrame,
    WorkspaceLight,
    WorkspaceBody,
    WorkspaceObject,
)
from ..base import RobotDescriptionArtifact, SceneDescriptionArtifact, validate_scene
from ..base.naming import (
    robot_actuator,
    robot_joint,
    robot_link,
    workspace_articulation,
    workspace_body,
    workspace_object,
    scene_camera,
    workspace_light,
)
from .camera import camera_pose


def serialize_scene(
    robot: CompositeRobot,
    robot_artifact: RobotDescriptionArtifact,
    workspace: Workspace,
    mounts: tuple[RobotMount, ...] = (),
) -> SceneDescriptionArtifact:
    """Prepare complete MJCF without allocating native MuJoCo state."""
    validate_scene(
        robot_artifact,
        workspace,
        supported_shapes=("box", "sphere", "cylinder", "mesh"),
    )
    _validate_camera_ids(robot, workspace)
    for articulation_id, articulation in workspace.articulations.items():
        if isinstance(articulation.source, UrdfAsset):
            raise ValueError(
                f"Workspace articulation '{articulation_id}' uses a deferred URDF; "
                "MuJoCo workspace scenes require an ArticulatedAsset"
            )

    lines = [f'<mujoco model="{escape(workspace.id)}">', '  <compiler angle="radian"/>']
    _write_assets(lines, robot, workspace)
    render_width = max((camera.resolution[0] for camera in (*robot.cameras, *workspace.rendering.cameras)), default=640)
    render_height = max((camera.resolution[1] for camera in (*robot.cameras, *workspace.rendering.cameras)), default=480)
    lines.extend((
        "  <visual>",
        f'    <global offwidth="{render_width}" offheight="{render_height}"/>',
        f'    <headlight ambient="{_values(workspace.rendering.ambient)}" '
        'diffuse="0.6 0.6 0.6" specular="0 0 0"/>',
        '    <rgba haze="0.15 0.25 0.35 1"/>',
        "  </visual>",
        "  <worldbody>",
    ))
    _write_layout(lines, workspace)
    _write_fixtures(lines, workspace)
    _write_objects(lines, workspace)
    mount = primary_robot_mount(mounts)
    robot_root_pose = (
        ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        if mount is None
        else resolve_robot_mount(robot, workspace, mount)
    )
    _write_robot(lines, robot, robot_root_pose, fixed_root=mount is not None, level=2)
    _write_unparented_rendering(lines, workspace, level=2)
    lines.append("  </worldbody>")

    attachments = resolve_robot_attachments(robot, workspace, mounts)

    def attachment_body(frame: WorkspaceFrame) -> str:
        """Resolve the native body name on either a primitive or normalized asset."""
        if frame.link_id is None:
            return workspace_body(frame.entity_id)
        source = workspace.articulations[frame.entity_id].source
        if isinstance(source, NormalizedObjectAsset):
            root = ElementTree.parse(source.mujoco_path).find('./worldbody/body')
            if root is not None and frame.link_id == root.get('name'):
                return workspace_object(frame.entity_id)
            return workspace_object(frame.entity_id, frame.link_id)
        return workspace_articulation(frame.entity_id, frame.link_id)

    if attachments:
        lines.append("  <equality>")
        for index, attachment in enumerate(attachments):
            position, quaternion = attachment.robot_in_workspace
            lines.append(
                f'    <weld name="attachment/{index}" '
                f'body1="{escape(attachment_body(attachment.workspace_frame))}" '
                f'body2="{escape(robot_link(attachment.robot_link_id))}" '
                f'relpose="{_values((*position, *quaternion))}" solref="0.005 1" solimp="0.99 0.999 0.001"/>'
            )
        lines.append("  </equality>")
    lines.append("  <contact>")
    for attachment in attachments:
        lines.append(
            f'    <exclude body1="{escape(attachment_body(attachment.workspace_frame))}" '
            f'body2="{escape(robot_link(attachment.robot_link_id))}"/>'
        )
    for pair in sorted(
        sorted(pair) for pair in robot.excluded_collision_pairs if len(pair) == 2
    ):
        lines.append(
            f'    <exclude body1="{escape(robot_link(pair[0]))}" '
            f'body2="{escape(robot_link(pair[1]))}"/>'
        )
    lines.append("  </contact>")

    lines.append("  <actuator>")
    for joint_id, actuator_id in robot_artifact.actuator_name_by_id.items():
        effort = robot_artifact.joint_control_meta[joint_id]["max_effort"]
        lines.append(
            f'    <motor name="{escape(robot_actuator(actuator_id))}" '
            f'joint="{escape(robot_joint(joint_id))}" gear="1" ctrllimited="true" '
            f'ctrlrange="{_number(-effort)} {_number(effort)}" forcelimited="true" '
            f'forcerange="{_number(-effort)} {_number(effort)}"/>'
        )
    lines.extend(("  </actuator>", "</mujoco>"))
    return SceneDescriptionArtifact(
        format="mjcf", robot=robot_artifact, workspace=workspace,
        xml=apply_fixture_parents("\n".join(lines), workspace),
        robot_root_pose=robot_root_pose, fixed_robot_root=mount is not None, attachments=attachments,
    )


def apply_fixture_parents(xml: str, workspace: Workspace) -> str:
    """Nest fixture roots under their parent bodies to create exact rigid attachments."""
    if not workspace.fixture_parents:
        return xml
    root = ElementTree.fromstring(xml)
    bodies = {body.get("name"): body for body in root.findall(".//worldbody//body")}
    owners = {child: parent for parent in root.iter() for child in parent if child.tag == "body"}

    def native_body(entity_id: str, link_id: str | None = None) -> ElementTree.Element:
        """Find a primitive, asset root, or authored asset link in the generated MJCF."""
        if entity_id in workspace.bodies:
            name = workspace_body(entity_id)
        else:
            item = workspace.articulations.get(entity_id) or workspace.all_objects[entity_id]
            source = getattr(item, "source", None)
            if isinstance(source, ArticulatedAsset):
                name = workspace_articulation(entity_id, link_id or source.root_link_id)
            elif isinstance(source, NormalizedObjectAsset):
                asset_root = ElementTree.parse(source.mujoco_path).find("./worldbody/body")
                name = (workspace_object(entity_id) if link_id is None or link_id == asset_root.get("name")
                        else workspace_object(entity_id, link_id))
            else:
                name = workspace_object(entity_id)
        try:
            return bodies[name]
        except KeyError:
            raise ValueError(f"Fixture parent body not found in MuJoCo: {entity_id}:{link_id}") from None

    for fixture_id, frame in workspace.fixture_parents.items():
        child = native_body(fixture_id)
        parent = native_body(frame.entity_id, frame.link_id)
        owners[child].remove(child)
        child.set("pos", _values(frame.local_pose[0]))
        child.set("quat", _values(frame.local_pose[1]))
        parent.append(child)
    return ElementTree.tostring(root, encoding="unicode")


def _validate_camera_ids(robot: CompositeRobot, workspace: Workspace) -> None:
    """Reject duplicate public camera IDs across robot and workspace sources."""
    camera_ids = [camera.id for camera in (*robot.cameras, *workspace.rendering.cameras)]
    if len(camera_ids) != len(set(camera_ids)):
        raise ValueError("Task camera IDs must be unique across robot and workspace")


def _write_assets(lines: list[str], robot: CompositeRobot, workspace: Workspace) -> None:
    lines.append("  <asset>")
    for mesh_name, mesh in sorted(robot.meshes.items()):
        _write_mesh(lines, f"robot/{mesh_name}", mesh)
    for articulation_id, articulation in sorted(workspace.articulations.items()):
        source = articulation.source
        if isinstance(source, ArticulatedAsset):
            for mesh_name, mesh in sorted(source.meshes.items()):
                _write_mesh(
                    lines,
                    workspace_articulation(articulation_id, f"mesh/{mesh_name}"),
                    mesh,
                )
    for body in workspace.bodies.values():
        for geometry in body.visuals:
            if geometry.texture_path is not None or geometry.material is not None:
                _write_workspace_material(lines, workspace_body(body.id), geometry)
    for item in workspace.all_objects.values():
        if not isinstance(item, WorkspaceObject):
            continue
        _, asset = _normalized_object_elements(item)
        if asset is not None:
            for child in asset:
                lines.append(f'    {ElementTree.tostring(child, encoding="unicode")}')
    for articulation in workspace.fixture_articulations.values():
        if isinstance(articulation.source, NormalizedObjectAsset):
            _, asset = _normalized_object_elements(WorkspaceObject(
                articulation.id, articulation.source, articulation.root_pose,
            ))
            if asset is not None:
                for child in asset:
                    lines.append(f'    {ElementTree.tostring(child, encoding="unicode")}')
    if isinstance(workspace.layout.ground, InfiniteGround):
        lines.extend((
        '    <texture name="groundplane_texture" type="2d" builtin="checker" '
        'rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" width="512" height="512"/>',
        '    <material name="groundplane_material" texture="groundplane_texture" '
        'texrepeat="5 5" texuniform="true" reflectance="0.2"/>',
        ))
    lines.append("  </asset>")


def _write_mesh(lines: list[str], name: str, mesh: MeshAsset) -> None:
    """Write an MJCF mesh asset, retaining file-backed source geometry."""
    if mesh.source_path is not None and mesh.source_unit_scale == 1.0:
        lines.append(
            f'    <mesh name="{escape(name)}" '
            f'file="{escape(str(mesh.source_path.resolve()))}"/>'
        )
        return
    vertices = " ".join(_values(vertex) for vertex in mesh.vertices)
    faces = " ".join(" ".join(str(index) for index in face) for face in mesh.faces)
    lines.append(
        f'    <mesh name="{escape(name)}" vertex="{vertices}" face="{faces}"/>'
    )


def _write_workspace_material(
    lines: list[str], owner_name: str, geometry: GeometrySpec,
) -> None:
    """Declare a workspace visual's surface material and optional file texture."""
    texture_name = _workspace_texture_name(owner_name, geometry)
    material_name = _workspace_material_name(owner_name, geometry)
    texture_path = geometry.texture_path
    attributes = [f'name="{escape(material_name)}"', f'rgba="{_values(geometry.rgba)}"']
    if texture_path is not None:
        # Box repeats span the face, matching SAPIEN and the workspace editor.
        texture_uniform = "false" if geometry.shape == "box" else "true"
        lines.append(
            f'    <texture name="{escape(texture_name)}" type="2d" '
            f'file="{escape(str(texture_path))}"/>'
        )
        attributes.extend((
            f'texture="{escape(texture_name)}"',
            f'texrepeat="{_values(geometry.texture_repeat)}" texuniform="{texture_uniform}"',
        ))
    material = geometry.material
    if material is not None:
        attributes.append(f'reflectance="{_number(material.reflectance)}"')
        if material.roughness is not None:
            # The native renderer uses Phong shininess rather than PBR roughness.
            attributes.append(f'shininess="{_number(1.0 - material.roughness)}"')
        if material.specular is not None:
            attributes.append(f'specular="{_number(material.specular)}"')
    lines.append(f'    <material {" ".join(attributes)}/>')


def _write_normalized_object(
    lines: list[str], item: WorkspaceObject, level: int, *, fixed_root: bool | None = None,
) -> None:
    """Embed one namespaced normalized MuJoCo object at its workspace pose."""
    body, _ = _normalized_object_elements(item, fixed_root=fixed_root)
    lines.append(f'{"  " * level}{ElementTree.tostring(body, encoding="unicode")}')


def _write_layout(lines: list[str], workspace: Workspace) -> None:
    """Serialize just the explicitly declared layout ground, walls, and roof."""
    ground = workspace.layout.ground
    if isinstance(ground, InfiniteGround):
        lines.append(
            f'    <geom name="{escape(workspace_body(ground.id))}" type="plane" '
            f'pos="0 0 {_number(ground.elevation_m)}" size="6 6 0.1" '
            f'rgba="{_values(ground.appearance)}" friction="1 0.05 0.01"/>'
        )
    for body in workspace.layout.finite_bodies.values():
        _write_workspace_body(lines, body, workspace, level=2)


def _write_fixtures(lines: list[str], workspace: Workspace) -> None:
    """Serialize fixed primitive and articulated fixture declarations."""
    for body in workspace.fixtures.values():
        _write_workspace_body(lines, body, workspace, level=2)
    for articulation in workspace.fixture_articulations.values():
        if isinstance(articulation.source, ArticulatedAsset):
            _write_workspace_articulation(lines, articulation, workspace, level=2)
        elif isinstance(articulation.source, NormalizedObjectAsset):
            _write_normalized_object(lines, WorkspaceObject(
                articulation.id, articulation.source, articulation.root_pose,
            ), level=2, fixed_root=True)


def _write_objects(lines: list[str], workspace: Workspace) -> None:
    """Serialize persistent and task-scoped movable assets and primitives."""
    for item in workspace.all_objects.values():
        if isinstance(item, WorkspaceObject):
            _write_normalized_object(lines, item, level=2)
        else:
            _write_task_primitive(lines, item, level=2)


def _write_task_primitive(lines: list[str], body: WorkspaceBody, level: int) -> None:
    """Write one dynamic task primitive using the workspace-object namespace."""
    indent = "  " * level
    name = workspace_object(body.id)
    lines.append(f'{indent}<body name="{escape(name)}" {_pose(body.pose)}>')
    lines.append(f'{indent}  <freejoint name="{escape(name + "/free")}"/>')
    assert body.inertial is not None
    _write_inertial(lines, body.inertial, level + 1)
    _write_geometries(lines, body.visuals, False, level + 1, name)
    _write_geometries(lines, body.collisions, True, level + 1, name)
    lines.append(f"{indent}</body>")


def _normalized_object_elements(
    item: WorkspaceObject, *, fixed_root: bool | None = None,
) -> tuple[ElementTree.Element, ElementTree.Element | None]:
    """Load, namespace, and place the body and assets for one normalized object."""
    root = ElementTree.parse(item.source.mujoco_path).getroot()
    body = root.find("./worldbody/body")
    if body is None:
        raise ValueError(f"Normalized object '{item.id}' has no root body")
    asset = root.find("asset")
    collision_meshes = {
        mesh.get("name")
        for mesh in root.findall("./asset/mesh")
        if "/collision/" in mesh.get("file", "")
    }
    for geometry in body.iter("geom"):
        if geometry.get("mesh") in collision_meshes:
            geometry.set("group", "3")
    names = {
        name: workspace_object(item.id, name)
        for element in root.iter()
        if (name := element.get("name")) is not None
    }
    for element in root.iter():
        name = element.get("name")
        if name in names:
            element.set("name", names[name])
        for attribute in ("mesh", "material", "texture", "joint", "body"):
            reference = element.get(attribute)
            if reference in names:
                element.set(attribute, names[reference])
        source_file = element.get("file")
        if source_file is not None and not Path(source_file).is_absolute():
            element.set("file", str((item.source.root / source_file).resolve()))
        if element.tag == "mesh" and item.source.scale != 1.0:
            scale = tuple(float(value) for value in element.get("scale", "1 1 1").split())
            element.set("scale", _values(tuple(value * item.source.scale for value in scale)))

    body.set("name", workspace_object(item.id))
    body.set("pos", _values(item.root_pose[0]))
    body.set("quat", _values(item.root_pose[1]))
    if item.fixed_root if fixed_root is None else fixed_root:
        for joint in tuple(body.findall("freejoint")):
            body.remove(joint)
    return deepcopy(body), None if asset is None else deepcopy(asset)


def _write_workspace_body(lines, body, workspace: Workspace, level: int) -> None:
    indent = "  " * level
    name = workspace_body(body.id)
    lines.append(f'{indent}<body name="{escape(name)}" {_pose(body.pose)}>')
    if not body.is_static:
        lines.append(f'{indent}  <freejoint name="{escape(name + "/free")}"/>')
        _write_inertial(lines, body.inertial, level + 1)
    _write_geometries(lines, body.visuals, False, level + 1, name)
    _write_geometries(lines, body.collisions, True, level + 1, name)
    _write_attached_rendering(lines, workspace, body.id, None, level + 1)
    lines.append(f"{indent}</body>")


def _write_workspace_articulation(
    lines: list[str],
    articulation: WorkspaceArticulation,
    workspace: Workspace,
    level: int,
) -> None:
    source = articulation.source
    assert isinstance(source, ArticulatedAsset)
    joints_by_parent: dict[str, list[ArticulatedJoint]] = {}
    for joint in source.joints:
        joints_by_parent.setdefault(joint.parent_link_id, []).append(joint)

    def write_link(
        link: ArticulatedLink,
        incoming: ArticulatedJoint | None,
        pose,
        current_level: int,
    ) -> None:
        indent = "  " * current_level
        name = workspace_articulation(articulation.id, link.id)
        lines.append(f'{indent}<body name="{escape(name)}" {_pose(pose)}>')
        if incoming is None and not articulation.fixed_root:
            lines.append(f'{indent}  <freejoint name="{escape(name + "/free")}"/>')
        elif incoming is not None and incoming.type != "fixed":
            _write_workspace_joint(lines, articulation.id, incoming, current_level + 1)
        _write_inertial(lines, link.inertial, current_level + 1)
        mesh_prefix = workspace_articulation(articulation.id, "mesh/")
        _write_geometries(lines, link.visuals, False, current_level + 1, name, mesh_prefix)
        _write_geometries(lines, link.collisions, True, current_level + 1, name, mesh_prefix)
        _write_attached_rendering(
            lines, workspace, articulation.id, link.id, current_level + 1
        )
        for joint in joints_by_parent.get(link.id, ()):
            write_link(
                source.links[joint.child_link_id], joint, joint.origin, current_level + 1
            )
        lines.append(f"{indent}</body>")

    write_link(source.links[source.root_link_id], None, articulation.root_pose, level)


def _write_workspace_joint(
    lines: list[str], articulation_id: str, joint: ArticulatedJoint, level: int
) -> None:
    kind = "hinge" if joint.type == "revolute" else "slide"
    attributes = [
        f'name="{escape(workspace_articulation(articulation_id, joint.id))}"',
        f'type="{kind}"',
        f'axis="{_values(joint.axis)}"',
        f'damping="{_number(joint.damping)}"',
    ]
    if joint.limits is not None:
        attributes.extend((
            'limited="true"',
            f'range="{_number(joint.limits[0])} {_number(joint.limits[1])}"',
        ))
    else:
        attributes.append('limited="false"')
    lines.append(f'{"  " * level}<joint {" ".join(attributes)}/>')


def _write_robot(
    lines: list[str], robot: CompositeRobot, root_pose, *, fixed_root: bool, level: int
) -> None:
    links = {link.id: link for link in robot.links}
    joints_by_parent: dict[str, list] = {}
    for joint in robot.joints:
        joints_by_parent.setdefault(joint.parent_link, []).append(joint)

    def write_link(link, incoming, pose, current_level: int) -> None:
        indent = "  " * current_level
        name = robot_link(link.id)
        lines.append(f'{indent}<body name="{escape(name)}" {_pose(pose)}>')
        if incoming is None:
            if not fixed_root:
                lines.append(f'{indent}  <freejoint name="{escape(name + "/free")}"/>')
        elif incoming.type in ("revolute", "prismatic"):
            lower, upper = incoming.control.joint_limits_rad or (
                -3.141592653589793,
                3.141592653589793,
            )
            lines.append(
                f'{indent}  <joint name="{escape(robot_joint(incoming.id))}" '
                f'type="{"hinge" if incoming.type == "revolute" else "slide"}" '
                f'axis="{_values(incoming.axis)}" '
                f'range="{_number(lower)} {_number(upper)}" '
                f'damping="{_number(incoming.control.damping)}" '
                f'frictionloss="{_number(incoming.control.frictionloss)}" '
                f'armature="{_number(incoming.control.armature)}"/>'
            )
        _write_inertial(lines, link.inertial, current_level + 1)
        _write_geometries(lines, link.visuals, False, current_level + 1, name, "robot/")
        _write_geometries(lines, link.collisions, True, current_level + 1, name, "robot/")
        for camera in robot.cameras:
            if camera.parent_link_id == link.id:
                _write_camera(lines, camera, camera_pose(camera.local_pose), current_level + 1)
        for joint in joints_by_parent.get(link.id, ()):
            write_link(links[joint.child_link], joint, joint.origin, current_level + 1)
        lines.append(f"{indent}</body>")

    write_link(
        links[robot.root_link],
        None,
        root_pose,
        level,
    )


def _write_inertial(lines: list[str], inertial: InertialSpec, level: int) -> None:
    tensor = inertial.inertia_kg_m2
    reordered = (tensor[0], tensor[3], tensor[5], tensor[1], tensor[2], tensor[4])
    lines.append(
        f'{"  " * level}<inertial pos="{_values(inertial.center_of_mass_m)}" '
        f'mass="{_number(inertial.mass_kg)}" fullinertia="{_values(reordered)}"/>'
    )


def _write_geometries(
    lines: list[str],
    geometries: Iterable[GeometrySpec],
    collision: bool,
    level: int,
    owner_name: str,
    mesh_prefix: str = "",
) -> None:
    for geometry in geometries:
        attributes = [
            f'name="{escape(owner_name + "/geom/" + geometry.id)}"',
            f'type="{geometry.shape}"',
            _pose(geometry.transform),
        ]
        if geometry.shape == "mesh":
            attributes.append(f'mesh="{escape(mesh_prefix + str(geometry.mesh))}"')
        else:
            attributes.append(f'size="{_values(geometry.size)}"')
        if collision:
            attributes.extend(('rgba="0 0 0 0"', 'contype="1"', 'conaffinity="1"'))
        else:
            if geometry.texture_path is not None or geometry.material is not None:
                attributes.append(
                    f'material="{escape(_workspace_material_name(owner_name, geometry))}"'
                )
            else:
                attributes.append(f'rgba="{_values(geometry.rgba)}"')
            attributes.extend(('contype="0"', 'conaffinity="0"', 'mass="0"'))
        lines.append(f'{"  " * level}<geom {" ".join(attributes)}/>')


def _workspace_texture_name(owner_name: str, geometry: GeometrySpec) -> str:
    """Return the deterministic MuJoCo texture name for one workspace visual."""
    return f"{owner_name}/texture/{geometry.id}"


def _workspace_material_name(owner_name: str, geometry: GeometrySpec) -> str:
    """Return the deterministic MuJoCo material name for one workspace visual."""
    return f"{owner_name}/material/{geometry.id}"


def _write_attached_rendering(
    lines: list[str],
    workspace: Workspace,
    entity_id: str,
    link_id: str | None,
    level: int,
) -> None:
    for camera in workspace.rendering.cameras:
        if _matches(camera.parent, entity_id, link_id):
            _write_camera(lines, camera, camera_pose(_relative_pose(camera.parent, camera.local_pose)), level)
    for light in workspace.rendering.lights:
        if _matches(light.parent, entity_id, link_id):
            _write_light(lines, light, _relative_pose(light.parent, light.local_pose), level)


def _write_unparented_rendering(
    lines: list[str], workspace: Workspace, level: int
) -> None:
    for camera in workspace.rendering.cameras:
        if camera.parent is None:
            _write_camera(lines, camera, camera_pose(camera.local_pose), level)
    for light in workspace.rendering.lights:
        if light.parent is None:
            _write_light(lines, light, light.local_pose, level)


def _write_camera(lines: list[str], camera: CameraSpec, pose, level: int) -> None:
    lines.append(
        f'{"  " * level}<camera name="{escape(scene_camera(camera.id))}" '
        f'{_pose(pose)} fovy="{_number(math.degrees(camera.vertical_fov_rad))}"/>'
    )


def _write_light(lines: list[str], light: WorkspaceLight, pose, level: int) -> None:
    position, quaternion = pose
    direction = rotate_vec(quaternion, (0.0, 0.0, -1.0))
    attributes = [
        f'name="{escape(workspace_light(light.id))}"',
        f'pos="{_values(position)}"',
        f'diffuse="{_values(light.color)}"',
        f'castshadow="{str(light.shadow).lower()}"',
    ]
    if light.type == "directional":
        attributes.extend(('directional="true"', f'dir="{_values(direction)}"'))
    else:
        # A 180-degree cutoff makes the native spotlight represent a point light.
        attributes.extend(('directional="false"', 'cutoff="180"'))
    lines.append(f'{"  " * level}<light {" ".join(attributes)}/>')


def _matches(
    frame: WorkspaceFrame | None, entity_id: str, link_id: str | None
) -> bool:
    return (
        frame is not None
        and frame.entity_id == entity_id
        and frame.link_id == link_id
    )


def _relative_pose(frame: WorkspaceFrame | None, local_pose):
    assert frame is not None
    return compose_transform(*frame.local_pose, *local_pose)


def _pose(transform) -> str:
    position, quaternion = transform
    return f'pos="{_values(position)}" quat="{_values(quaternion)}"'


def _values(values) -> str:
    return " ".join(_number(value) for value in values)


def _number(value: float) -> str:
    text = f"{float(value):.10g}"
    return "0" if text == "-0" else text


__all__ = ["serialize_scene"]
