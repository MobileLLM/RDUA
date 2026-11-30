"""Translate resolved physical robots into deterministic MJCF artifacts."""

from __future__ import annotations

from html import escape
import math

from ..base import RobotDescriptionArtifact
from ..base.naming import scene_camera
from ...core import CompositeRobot
from .camera import camera_pose


def serialize_robot(robot: CompositeRobot) -> RobotDescriptionArtifact:
    """Serialize one resolved robot into a complete, viewer-ready MJCF artifact."""
    # Step 1: index the physical graph for deterministic tree traversal.
    links_by_id = {link.id: link for link in robot.links}
    children_by_link: dict[str, list] = {}
    for physical_joint in robot.joints:
        children_by_link.setdefault(physical_joint.parent_link, []).append(
            physical_joint
        )
    active_joints = {
        physical_joint.id: physical_joint
        for physical_joint in robot.joints
        if physical_joint.type in ("revolute", "prismatic")
    }

    # Step 2: start the document and write global compiler settings.
    lines = [f'<mujoco model="{escape(robot.name)}">']
    lines.append('  <compiler angle="radian"/>')

    # Step 3: retain source-backed mesh files so MuJoCo avoids parsing their
    # large vertex and face arrays from XML on every runtime creation.
    lines.append("  <asset>")
    for name, mesh in sorted(robot.meshes.items()):
        if mesh.source_path is not None and mesh.source_unit_scale == 1.0:
            lines.append(
                f'    <mesh name="{escape(name)}" '
                f'file="{escape(str(mesh.source_path.resolve()))}"/>'
            )
            continue
        vertices = " ".join(
            " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in vertex
            )
            for vertex in mesh.vertices
        )
        faces = " ".join(
            " ".join(str(index) for index in face) for face in mesh.faces
        )
        lines.append(
            f'    <mesh name="{escape(name)}" vertex="{vertices}" '
            f'face="{faces}"/>'
        )
    lines.extend((
        '    <texture name="skybox" type="skybox" builtin="gradient" '
        'rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>',
        '    <texture name="groundplane_texture" type="2d" builtin="checker" '
        'rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" width="512" height="512"/>',
        '    <material name="groundplane_material" texture="groundplane_texture" '
        'texrepeat="5 5" texuniform="true" reflectance="0.2"/>',
    ))
    lines.append("  </asset>")
    render_width = max((camera.resolution[0] for camera in robot.cameras), default=640)
    render_height = max((camera.resolution[1] for camera in robot.cameras), default=480)
    lines.extend((
        "  <visual>",
        f'    <global offwidth="{render_width}" offheight="{render_height}"/>',
        '    <headlight ambient="0.3 0.3 0.3" diffuse="0.6 0.6 0.6" specular="0 0 0"/>',
        '    <rgba haze="0.15 0.25 0.35 1"/>',
        "  </visual>",
    ))

    # Step 4: serialize the physical graph as MJCF's nested body hierarchy.
    lines.append("  <worldbody>")
    lines.extend((
        '    <geom name="ground" type="plane" pos="0 0 -0.055" size="6 6 0.1" '
        'material="groundplane_material" friction="1 0.05 0.01"/>',
        '    <light name="sun" pos="0 0 3" dir="0 0 -1" directional="true" '
        'diffuse="0.8 0.8 0.8" specular="0.2 0.2 0.2" castshadow="false"/>',
    ))
    pending_bodies = [(links_by_id[robot.root_link], 2, None, False)]
    while pending_bodies:
        link, level, parent_joint, closing = pending_bodies.pop()
        indent = "  " * level
        if closing:
            lines.append(f"{indent}</body>")
            continue

        # Step 4a: open the body at its parent joint transform.
        if parent_joint is None:
            position = (0.0, 0.0, 0.0)
            quaternion = (1.0, 0.0, 0.0, 0.0)
        else:
            position, quaternion = parent_joint.origin
        position_text = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in position
        )
        quaternion_text = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in quaternion
        )
        lines.append(
            f'{indent}<body name="{escape(link.id)}" pos="{position_text}" '
            f'quat="{quaternion_text}">'
        )

        # Step 4b: write the link's mass, center of mass, and inertia tensor.
        inertia = link.inertial.inertia_kg_m2
        mjcf_inertia = (
            inertia[0], inertia[3], inertia[5], inertia[1], inertia[2], inertia[4],
        )
        center_of_mass = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in link.inertial.center_of_mass_m
        )
        inertia_text = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in mjcf_inertia
        )
        mass = f"{float(link.inertial.mass_kg):.10g}"
        mass = "0" if mass == "-0" else mass
        lines.append(
            f'{indent}  <inertial pos="{center_of_mass}" mass="{mass}" '
            f'fullinertia="{inertia_text}"/>'
        )

        # A MuJoCo body without a joint is welded to its parent.  Give the
        # articulation root a free joint so its default behavior matches
        # SAPIEN's ``fix_root_link = False`` loader configuration.
        if parent_joint is None:
            lines.append(f'{indent}  <freejoint name="{escape(link.id)}__free"/>')

        # Step 4c: convert an incoming neutral revolute joint into an MJCF hinge.
        if parent_joint is not None and parent_joint.type in ("revolute", "prismatic"):
            lower, upper = parent_joint.control.joint_limits_rad or (-3.141592653589793, 3.141592653589793)
            axis = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in parent_joint.axis
            )
            lower_text = f"{float(lower):.10g}"
            upper_text = f"{float(upper):.10g}"
            damping = f"{float(parent_joint.control.damping):.10g}"
            frictionloss = f"{float(parent_joint.control.frictionloss):.10g}"
            armature = f"{float(parent_joint.control.armature):.10g}"
            lines.append(
                f'{indent}  <joint name="{escape(parent_joint.id)}" type="{"hinge" if parent_joint.type == "revolute" else "slide"}" '
                f'axis="{axis}" range="{lower_text} {upper_text}" '
                f'damping="{damping}" frictionloss="{frictionloss}" armature="{armature}"/>'
            )

        # Step 4d: serialize visual and collision geometries owned by this link.
        for geometry, collision in (
            *((geometry, False) for geometry in link.visuals),
            *((geometry, True) for geometry in link.collisions),
        ):
            position_text = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in geometry.position
            )
            quaternion_text = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in geometry.quaternion
            )
            attributes = [
                f'name="{escape(geometry.id)}"',
                f'type="{geometry.shape}"',
                f'pos="{position_text}"',
                f'quat="{quaternion_text}"',
            ]
            if geometry.shape == "mesh":
                attributes.append(f'mesh="{escape(geometry.mesh or "")}"')
            else:
                size = " ".join(
                    "0" if (text := f"{float(value):.10g}") == "-0" else text
                    for value in geometry.size
                )
                attributes.append(f'size="{size}"')
            if collision:
                attributes.extend(
                    ('rgba="0 0 0 0"', 'contype="1"', 'conaffinity="1"', 'density="0"')
                )
            else:
                rgba = " ".join(
                    "0" if (text := f"{float(value):.10g}") == "-0" else text
                    for value in geometry.rgba
                )
                attributes.extend(
                    (f'rgba="{rgba}"', 'contype="0"', 'conaffinity="0"', 'mass="0"')
                )
            lines.append(f"{indent}  <geom {' '.join(attributes)}/>")

        for camera in robot.cameras:
            if camera.parent_link_id == link.id:
                position, quaternion = camera_pose(camera.local_pose)
                lines.append(
                    f'{indent}  <camera name="{escape(scene_camera(camera.id))}" '
                    f'pos="{" ".join(str(value) for value in position)}" '
                    f'quat="{" ".join(str(value) for value in quaternion)}" '
                    f'fovy="{math.degrees(camera.vertical_fov_rad)}"/>'
                )

        # Step 4e: defer the closing tag, then visit child bodies in source order.
        pending_bodies.append((link, level, parent_joint, True))
        for child_joint in reversed(children_by_link.get(link.id, ())):
            pending_bodies.append(
                (links_by_id[child_joint.child_link], level + 1, child_joint, False)
            )
    lines.append("  </worldbody>")

    # Step 5: write explicitly excluded link collision pairs.
    lines.append("  <contact>")
    excluded_pairs = sorted(
        sorted(pair)
        for pair in robot.excluded_collision_pairs
        if len(pair) == 2
    )
    for first, second in excluded_pairs:
        lines.append(
            f'    <exclude body1="{escape(first)}" body2="{escape(second)}"/>'
        )
    lines.append("  </contact>")

    # Step 6: create a torque motor for every controllable revolute joint.
    lines.append("  <actuator>")
    for physical_joint in active_joints.values():
        if not physical_joint.control.motorized:
            continue
        torque_limit = physical_joint.control.torque_limit_nm
        lower_limit = f"{float(-torque_limit):.10g}"
        upper_limit = f"{float(torque_limit):.10g}"
        lines.append(
            f'    <motor name="{escape(physical_joint.id)}__motor" '
            f'joint="{escape(physical_joint.id)}" gear="1" ctrllimited="true" '
            f'ctrlrange="{lower_limit} {upper_limit}" forcelimited="true" '
            f'forcerange="{lower_limit} {upper_limit}"/>'
        )
    lines.extend(("  </actuator>", "</mujoco>"))

    # Step 7: package XML and engine-neutral runtime name/control maps.
    joint_control_meta = {}
    for joint_id, physical_joint in active_joints.items():
        lower, upper = physical_joint.control.joint_limits_rad or (-3.141592653589793, 3.141592653589793)
        joint_control_meta[joint_id] = {
            "coordinate_type": physical_joint.control.coordinate_type,
            "position_min": lower,
            "position_max": upper,
            "damping": physical_joint.control.damping,
            "frictionloss": physical_joint.control.frictionloss,
            "armature": physical_joint.control.armature,
            "kp": physical_joint.control.kp,
            "kd": physical_joint.control.kd,
            "max_effort": physical_joint.control.max_effort,
            "motorized": physical_joint.control.motorized,
        }
    return RobotDescriptionArtifact(
        format="mjcf",
        xml="\n".join(lines),
        joint_name_by_id={joint_id: joint_id for joint_id in active_joints},
        link_name_by_module_id={
            module_id: link_id
            for (module_id, frame), link_id in robot.module_links.items()
            if frame == "root"
        },
        actuator_name_by_id={joint_id: f"{joint_id}__motor" for joint_id, joint in active_joints.items()
                             if joint.control.motorized},
        joint_control_meta=joint_control_meta,
    )


__all__ = ["serialize_robot"]
