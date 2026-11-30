"""Translate resolved physical robots into deterministic URDF artifacts."""

from __future__ import annotations

from html import escape
import math

from ..base import RobotDescriptionArtifact
from ...core import CompositeRobot


def serialize_robot(robot: CompositeRobot) -> RobotDescriptionArtifact:
    """Serialize one resolved robot into a URDF document and OBJ mesh assets."""
    # Step 1: select controllable joints for runtime metadata and control maps.
    active_joints = {
        physical_joint.id: physical_joint
        for physical_joint in robot.joints
        if physical_joint.type in ("revolute", "prismatic")
    }

    # Step 2: retain original mesh files when available. Rewriting CAD source
    # meshes as temporary OBJ files makes every SAPIEN load serialize and parse
    # the same geometry twice. In-memory meshes still receive portable assets.
    assets: dict[str, bytes] = {}
    mesh_paths: dict[str, str] = {}
    for name, mesh in sorted(robot.meshes.items()):
        if mesh.source_path is not None and mesh.source_unit_scale == 1.0:
            mesh_paths[name] = str(mesh.source_path.resolve())
            continue
        obj_lines = [
            "v " + " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in vertex
            )
            for vertex in mesh.vertices
        ]
        obj_lines.extend(
            f"f {first + 1} {second + 1} {third + 1}"
            for first, second, third in mesh.faces
        )
        assets[f"meshes/{name}.obj"] = ("\n".join(obj_lines) + "\n").encode("ascii")
        mesh_paths[name] = f"meshes/{name}.obj"

    # Step 3: open the URDF document.
    lines = [f'<robot name="{escape(robot.name)}">']

    # Step 4: serialize every physical link with inertia, visuals, and collisions.
    for link in robot.links:
        lines.append(f'  <link name="{escape(link.id)}">')

        # Step 4a: write the link's mass, center of mass, and inertia tensor.
        inertia = link.inertial.inertia_kg_m2
        center_of_mass = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in link.inertial.center_of_mass_m
        )
        mass = f"{float(link.inertial.mass_kg):.10g}"
        mass = "0" if mass == "-0" else mass
        inertia_values = [
            f"{float(value):.10g}" for value in inertia
        ]
        inertia_values = ["0" if value == "-0" else value for value in inertia_values]
        lines.append(
            f'    <inertial><origin xyz="{center_of_mass}" rpy="0 0 0"/>'
            f'<mass value="{mass}"/><inertia ixx="{inertia_values[0]}" '
            f'ixy="{inertia_values[1]}" ixz="{inertia_values[2]}" '
            f'iyy="{inertia_values[3]}" iyz="{inertia_values[4]}" '
            f'izz="{inertia_values[5]}"/></inertial>'
        )

        # Step 4b: serialize link-local visual and collision geometries.
        for geometry, kind in (
            *((geometry, "visual") for geometry in link.visuals),
            *((geometry, "collision") for geometry in link.collisions),
        ):
            position = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in geometry.position
            )
            w, x, y, z = geometry.quaternion
            roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            rpy = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in (roll, pitch, yaw)
            )
            if geometry.shape == "box":
                dimensions = " ".join(
                    "0" if (text := f"{float(2.0 * value):.10g}") == "-0" else text
                    for value in geometry.size
                )
                shape = f'<box size="{dimensions}"/>'
            elif geometry.shape == "cylinder":
                radius = f"{float(geometry.size[0]):.10g}"
                length = f"{float(2.0 * geometry.size[1]):.10g}"
                shape = f'<cylinder radius="{radius}" length="{length}"/>'
            elif geometry.shape == "sphere":
                radius = f"{float(geometry.size[0]):.10g}"
                shape = f'<sphere radius="{radius}"/>'
            elif geometry.shape == "mesh" and geometry.mesh:
                shape = f'<mesh filename="{escape(mesh_paths[geometry.mesh])}"/>'
            else:
                raise ValueError(f"Unsupported geometry '{geometry.id}'")
            lines.extend(
                (
                    f'    <{kind} name="{escape(geometry.id)}">',
                    f'      <origin xyz="{position}" rpy="{rpy}"/>',
                    f"      <geometry>{shape}</geometry>",
                )
            )
            if kind == "visual":
                rgba = " ".join(
                    "0" if (text := f"{float(value):.10g}") == "-0" else text
                    for value in geometry.rgba
                )
                lines.append(
                    f'      <material name="{escape(geometry.id)}_material">'
                    f'<color rgba="{rgba}"/></material>'
                )
            lines.append(f"    </{kind}>")
        lines.append("  </link>")

    # Step 5: serialize all physical graph edges as flat URDF joint declarations.
    for physical_joint in robot.joints:
        position, quaternion = physical_joint.origin
        position_text = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in position
        )
        w, x, y, z = quaternion
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        rpy = " ".join(
            "0" if (text := f"{float(value):.10g}") == "-0" else text
            for value in (roll, pitch, yaw)
        )
        lines.extend(
            (
                f'  <joint name="{escape(physical_joint.id)}" '
                f'type="{physical_joint.type}">',
                f'    <parent link="{escape(physical_joint.parent_link)}"/>'
                f'<child link="{escape(physical_joint.child_link)}"/>',
                f'    <origin xyz="{position_text}" rpy="{rpy}"/>',
            )
        )
        if physical_joint.type in ("revolute", "prismatic"):
            lower, upper = physical_joint.control.joint_limits_rad or (-math.pi, math.pi)
            axis = " ".join(
                "0" if (text := f"{float(value):.10g}") == "-0" else text
                for value in physical_joint.axis
            )
            lower_text = f"{lower:.10g}"
            upper_text = f"{upper:.10g}"
            effort = f"{float(physical_joint.control.torque_limit_nm):.10g}"
            damping = f"{float(physical_joint.control.damping):.10g}"
            lines.extend(
                (
                    f'    <axis xyz="{axis}"/>',
                    f'    <limit lower="{lower_text}" upper="{upper_text}" '
                    f'effort="{effort}" velocity="20"/>',
                    f'    <dynamics damping="{damping}"/>',
                )
            )
        lines.append("  </joint>")
    lines.append("</robot>")

    # Step 6: package URDF text, assets, and engine-neutral runtime maps.
    joint_control_meta = {}
    for joint_id, physical_joint in active_joints.items():
        lower, upper = physical_joint.control.joint_limits_rad or (-math.pi, math.pi)
        joint_control_meta[joint_id] = {
            "coordinate_type": physical_joint.control.coordinate_type,
            "position_min": lower,
            "position_max": upper,
            "damping": physical_joint.control.damping,
            "armature": physical_joint.control.armature,
            "kp": physical_joint.control.kp,
            "kd": physical_joint.control.kd,
            "max_effort": physical_joint.control.max_effort,
            "motorized": physical_joint.control.motorized,
        }
    return RobotDescriptionArtifact(
        format="urdf",
        xml="\n".join(lines),
        assets=assets,
        joint_name_by_id={joint_id: joint_id for joint_id in active_joints},
        actuator_name_by_id={
            joint_id: joint_id for joint_id, joint in active_joints.items() if joint.control.motorized
        },
        link_name_by_module_id={
            module_id: link_id
            for (module_id, frame), link_id in robot.module_links.items()
            if frame == "root"
        },
        joint_control_meta=joint_control_meta,
    )


__all__ = ["serialize_robot"]
