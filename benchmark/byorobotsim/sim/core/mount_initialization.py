"""Solve mounted robot assemblies before advancing physics."""

from __future__ import annotations

from typing import Callable, Mapping

import numpy as np
from scipy.optimize import least_squares

from .mount import RobotMount, resolve_robot_attachments, resolve_robot_mount, primary_robot_mount
from .robot import CompositeRobot, JointPose
from .spatial import compose_transform, quat_inv, quat_mul
from .types import Transform
from .workspace import Workspace, _asset_link_pose


class MountInitializationError(ValueError):
    """No compatible assembly was found within the robot joint limits."""


class MountConstraintError(RuntimeError):
    """A simulated rigid attachment separated beyond the allowed tolerance."""


def mount_pose_error(actual: Transform, expected: Transform) -> np.ndarray:
    """Return translation in metres and shortest rotation vector in radians."""
    quaternion = np.asarray(quat_mul(expected[1], quat_inv(actual[1])), dtype=float)
    if quaternion[0] < 0:
        quaternion = -quaternion
    sine = float(np.linalg.norm(quaternion[1:]))
    rotation = quaternion[1:] * (2 * np.arctan2(sine, quaternion[0]) / sine if sine > 1e-12 else 2)
    return np.concatenate((np.asarray(actual[0]) - expected[0], rotation))


def solve_mount_pose(
    robot: CompositeRobot, workspace: Workspace, mounts: tuple[RobotMount, ...], seed: JointPose,
    *, accept_pose: Callable[[JointPose], bool] | None = None,
    body_poses: Mapping[tuple[str, str | None], Transform] | None = None,
) -> JointPose:
    """Fit secondary attachments with deterministic bounded IK, keeping workspace joints fixed.

    The supplied pose selects the preferred branch. Failure means the numerical
    search found no compatible pose, not a proof of global unreachability.
    """
    robot.forward_kinematics(seed)
    attachments = resolve_robot_attachments(robot, workspace, mounts)
    if not attachments:
        return seed
    primary = primary_robot_mount(mounts)
    if primary is None:
        raise MountInitializationError("Secondary attachments require a primary mount")
    root_pose = resolve_robot_mount(robot, workspace, primary)
    targets = []
    for attachment in attachments:
        frame = attachment.workspace_frame
        if body_poses is not None:
            body_pose = body_poses[(frame.entity_id, frame.link_id)]
        elif frame.link_id is None:
            body_pose = workspace.bodies[frame.entity_id].pose
        else:
            body_pose = _asset_link_pose(workspace.articulations[frame.entity_id], frame.link_id)
        targets.append(compose_transform(*body_pose, *attachment.robot_in_workspace))
    joints = [joint for joint in robot.joints if joint.type in {"revolute", "prismatic"}]
    variable = [joint for joint in joints if joint.control.position_limits is None
                or joint.control.position_limits[0] < joint.control.position_limits[1]]
    bounds = np.asarray([joint.control.position_limits or (-np.inf, np.inf) for joint in variable])
    positions = dict(seed.positions_rad)

    def residual(values: np.ndarray) -> np.ndarray:
        """Evaluate every rigid attachment at one candidate robot pose."""
        positions.update(zip((joint.id for joint in variable), map(float, values)))
        transforms = robot.forward_kinematics(JointPose(dict(positions)))
        return np.concatenate([
            mount_pose_error(compose_transform(*root_pose, *transforms[item.robot_link_id]), target)
            for item, target in zip(attachments, targets)
        ])

    start = np.asarray([positions[joint.id] for joint in variable])
    best = start.copy()
    best_error = float(np.max(np.abs(residual(best))))
    def acceptable(values: np.ndarray) -> bool:
        """Reject assembled branches that collide with the robot or the scene."""
        residual(values)
        pose = JointPose(dict(positions))
        return not robot.check_collisions(pose).contacts and (accept_pose is None or accept_pose(pose))

    accepted = best_error <= 1e-6 and acceptable(best)
    if variable and not accepted:
        rng = np.random.default_rng(0)
        for attempt in range(25):
            candidate = start if attempt == 0 else np.clip(
                start + rng.normal(0, 3.0, len(start)), bounds[:, 0], bounds[:, 1],
            )
            result = least_squares(residual, candidate, bounds=(bounds[:, 0], bounds[:, 1]),
                                   max_nfev=400, ftol=1e-12, xtol=1e-12, gtol=1e-12)
            error = float(np.max(np.abs(residual(result.x))))
            if error < best_error:
                best, best_error = result.x.copy(), error
            if error <= 1e-6 and acceptable(result.x):
                best, best_error, accepted = result.x.copy(), error, True
                break
    residual(best)
    if not accepted:
        names = ", ".join(item.robot_link_id for item in attachments)
        raise MountInitializationError(
            f"Cannot initialize mounts [{names}]: no collision-free assembly found; best residual {best_error:.6g}, tolerance 1e-6 "
            "(metres/radians). Check mount placement, workspace initial joints, robot reach, "
            "joint limits, or supply a different initial pose as an IK seed."
        )
    for joint in variable:
        if joint.type != "revolute":
            continue
        value = positions[joint.id]
        wrapped = value + 2 * np.pi * round((seed.positions_rad[joint.id] - value) / (2 * np.pi))
        lower, upper = joint.control.position_limits or (-np.inf, np.inf)
        if lower <= wrapped <= upper:
            positions[joint.id] = float(wrapped)
    return JointPose(dict(positions))
