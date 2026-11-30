"""Compose mounted robot instances into one engine-neutral fixed articulation."""

from __future__ import annotations

from dataclasses import replace
from typing import Mapping
from urllib.parse import quote

from ..core import CompositeRobot, JointPose, RobotMount, Workspace
from ..core.mount import mount_link_frame, primary_robot_mount, resolve_robot_mount, validate_secondary_robot_mounts
from ..core.robot import GeometrySpec, PhysicalJoint
from ..core.spatial import compose_transform, quat_inv, rotate_vec


def compose_robots(
    robots: Mapping[str, CompositeRobot],
    workspace: Workspace,
    mounts: Mapping[str, tuple[RobotMount, ...]],
    initial_poses: Mapping[str, JointPose],
) -> tuple[CompositeRobot, tuple[RobotMount, ...], JointPose, dict[str, tuple[str, ...]]]:
    """Join fixed robot roots while preserving per-instance control ownership.

    The first instance retains its IDs for existing task frame references.
    Additional instances use escaped ``robot_id/local_id`` names. Fixed edges
    between mounted roots preserve their relative world poses in both engines.
    """
    if not robots or any(not isinstance(key, str) or not key for key in robots):
        raise ValueError("robots must contain non-empty string instance IDs")
    if set(mounts) != set(robots) or set(initial_poses) != set(robots):
        raise ValueError("Robot, mount, and initial-pose mappings must have identical keys")
    first_id = next(iter(robots))
    first = robots[first_id]
    root_poses = {}
    for robot_id, robot in robots.items():
        if not isinstance(robot, CompositeRobot):
            raise TypeError(f"Robot '{robot_id}' must be a CompositeRobot")
        if any(not isinstance(mount, RobotMount) for mount in mounts[robot_id]):
            raise TypeError(f"Robot '{robot_id}' mounts must contain RobotMount instances")
        primary = primary_robot_mount(mounts[robot_id])
        if primary is None:
            raise ValueError(f"Robot '{robot_id}' must have one primary workspace mount")
        validate_secondary_robot_mounts(robot, workspace, mounts[robot_id])
        robot.forward_kinematics(initial_poses[robot_id])
        root_poses[robot_id] = resolve_robot_mount(robot, workspace, primary)
        if robot.controller != first.controller:
            raise ValueError("Mounted robots must share controller defaults")

    links, joints = list(first.links), list(first.joints)
    meshes, frames = dict(first.meshes), dict(first.frames)
    module_links, grippers = dict(first.module_links), dict(first.gripper_controls)
    cameras, exclusions = list(first.cameras), set(first.excluded_collision_pairs)
    positions = dict(initial_poses[first_id].positions_rad)
    combined_mounts = list(mounts[first_id])
    joint_groups = {
        first_id: tuple(joint.id for joint in first.joints if joint.type in {"revolute", "prismatic"}),
    }
    first_position, first_quaternion = root_poses[first_id]
    inverse_quaternion = quat_inv(first_quaternion)
    inverse_position = rotate_vec(inverse_quaternion, tuple(-value for value in first_position))

    for robot_id, robot in list(robots.items())[1:]:
        def scoped(local_id: str) -> str:
            """Escape both ID segments so distinct instances cannot alias each other."""
            return f"{quote(robot_id, safe='')}/{quote(local_id, safe='')}"

        def geometry_with_scope(geometry: GeometrySpec) -> GeometrySpec:
            """Retain geometry while remapping its ID and optional mesh reference."""
            return replace(
                geometry, id=scoped(geometry.id),
                mesh=None if geometry.mesh is None else scoped(geometry.mesh),
            )

        links.extend(replace(
            link, id=scoped(link.id), module_id=scoped(link.module_id),
            visuals=tuple(geometry_with_scope(item) for item in link.visuals),
            collisions=tuple(geometry_with_scope(item) for item in link.collisions),
        ) for link in robot.links)
        joints.extend(replace(
            joint, id=scoped(joint.id), parent_link=scoped(joint.parent_link),
            child_link=scoped(joint.child_link),
        ) for joint in robot.joints)
        # The separator cannot appear in escaped local IDs, keeping this edge unique.
        joints.append(PhysicalJoint(
            f"{quote(robot_id, safe='')}/mount/root", first.root_link, scoped(robot.root_link),
            "fixed", compose_transform(inverse_position, inverse_quaternion, *root_poses[robot_id]),
        ))
        for label, existing, incoming in (
            ("mesh", meshes, robot.meshes),
            ("frame", frames, robot.frames),
            ("gripper", grippers, robot.gripper_controls),
        ):
            if set(existing).intersection(scoped(key) for key in incoming):
                raise ValueError(f"Robot '{robot_id}' names collide with existing {label} IDs")
        meshes.update({scoped(key): replace(mesh, name=scoped(key)) for key, mesh in robot.meshes.items()})
        frames.update({scoped(key): replace(
            frame, id=scoped(frame.id), parent_link_id=scoped(frame.parent_link_id),
        ) for key, frame in robot.frames.items()})
        module_links.update({
            (scoped(module_id), frame): scoped(link_id)
            for (module_id, frame), link_id in robot.module_links.items()
        })
        grippers.update({scoped(key): replace(
            control, module_id=scoped(control.module_id),
            open_targets={scoped(key): value for key, value in control.open_targets.items()},
            closed_targets={scoped(key): value for key, value in control.closed_targets.items()},
        ) for key, control in robot.gripper_controls.items()})
        cameras.extend(
            replace(camera, id=scoped(camera.id), parent_link_id=scoped(camera.parent_link_id))
            for camera in robot.cameras
        )
        exclusions.update(
            frozenset(scoped(link_id) for link_id in pair) for pair in robot.excluded_collision_pairs
        )
        positions.update({scoped(key): value for key, value in initial_poses[robot_id].positions_rad.items()})
        for secondary in mounts[robot_id]:
            if secondary.role != "secondary":
                continue
            link_id, frame = mount_link_frame(robot, secondary)
            if link_id != robot.root_link:
                combined_mounts.append(RobotMount.frame(
                    replace(frame, parent_link_id=scoped(link_id)), secondary.workspace_frame,
                    role="secondary", twist_rad=secondary.twist_rad,
                ))
        joint_groups[robot_id] = tuple(
            scoped(joint.id) for joint in robot.joints if joint.type in {"revolute", "prismatic"}
        )

    for label, identifiers in (
        ("link", [link.id for link in links]),
        ("joint", [joint.id for joint in joints]),
        ("camera", [camera.id for camera in cameras]),
    ):
        if len(identifiers) != len(set(identifiers)):
            raise ValueError(f"Robot instance names collide with existing {label} IDs")
    combined = replace(
        first, links=tuple(links), joints=tuple(joints), meshes=meshes, frames=frames,
        module_links=module_links, gripper_controls=grippers, cameras=tuple(cameras),
        excluded_collision_pairs=frozenset(exclusions),
    )
    return combined, tuple(combined_mounts), JointPose(positions), joint_groups
