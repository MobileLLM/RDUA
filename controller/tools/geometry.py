"""Explicit frame transforms and RGB-D projection, without simulator access."""

import numpy as np
from scipy.ndimage import binary_erosion

from .protocol import ToolError


def pose(value):
    try:
        position = np.asarray(value["position"], dtype=float)
        quaternion = np.asarray(value["quaternion_wxyz"], dtype=float)
        if position.shape != (3,) or quaternion.shape != (4,):
            raise ValueError("expected position[3] and quaternion_wxyz[4]")
        if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
            raise ValueError("pose must be finite")
        norm = np.linalg.norm(quaternion)
        if abs(norm - 1) > 0.001:
            raise ValueError("quaternion must have unit norm")
        return {"position": position.tolist(), "quaternion_wxyz": (quaternion / norm).tolist()}
    except (KeyError, TypeError, ValueError) as exc:
        raise ToolError(f"Invalid pose: {exc}") from exc


def rotation(quaternion):
    scalar, first, second, third = quaternion
    return np.array([
        [1 - 2 * (second * second + third * third), 2 * (first * second - scalar * third),
         2 * (first * third + scalar * second)],
        [2 * (first * second + scalar * third), 1 - 2 * (first * first + third * third),
         2 * (second * third - scalar * first)],
        [2 * (first * third - scalar * second), 2 * (second * third + scalar * first),
         1 - 2 * (first * first + second * second)],
    ])


def compose(left, right):
    left, right = pose(left), pose(right)
    left_quat, right_quat = np.array(left["quaternion_wxyz"]), np.array(right["quaternion_wxyz"])
    quaternion = np.concatenate((
        [left_quat[0] * right_quat[0] - np.dot(left_quat[1:], right_quat[1:])],
        left_quat[0] * right_quat[1:] + right_quat[0] * left_quat[1:]
        + np.cross(left_quat[1:], right_quat[1:]),
    ))
    return pose({
        "position": np.array(left["position"]) + rotation(left_quat) @ right["position"],
        "quaternion_wxyz": quaternion,
    })


def inverse(value):
    value = pose(value)
    quaternion = np.array(value["quaternion_wxyz"]) * [1, -1, -1, -1]
    return pose({
        "position": -rotation(quaternion) @ value["position"],
        "quaternion_wxyz": quaternion,
    })


def masked_points(depth, mask, calibration, *, min_points=32, erode=True):
    """Use optical camera coordinates: x right, y down, z forward in metres."""
    try:
        depth = np.asarray(depth, dtype=float)
        intrinsic = np.asarray(calibration["intrinsics"], dtype=float)
        width, height = calibration["resolution"]
        if depth.shape != mask.shape or depth.shape != (height, width):
            raise ValueError("RGB, depth, mask, and calibration resolutions must match")
        if intrinsic.shape != (3, 3) or not np.isfinite(intrinsic).all():
            raise ValueError("intrinsics must be a finite 3x3 matrix")
        if intrinsic[0, 0] <= 0 or intrinsic[1, 1] <= 0 or not np.allclose(intrinsic[2], [0, 0, 1]):
            raise ValueError("invalid pinhole intrinsics")
        near = float(calibration.get("near_m", 0))
        far = float(calibration["far_m"])
        if not np.isfinite([near, far]).all() or near < 0 or far <= near:
            raise ValueError("calibration requires finite near/far depth limits")
        # Segmentation boundaries can include background depth (especially small,
        # distant objects). Exclude one boundary pixel when enough interior data
        # remains; preserve thin handles that have no usable eroded interior.
        interior = binary_erosion(mask, border_value=1)
        depth_valid = np.isfinite(depth) & (depth > near) & (depth < far)
        projection_mask = interior if erode and np.count_nonzero(interior & depth_valid) >= 32 else mask
        valid = projection_mask & depth_valid
        rows, columns = np.nonzero(valid)
        if len(rows) < min_points:
            raise ValueError(f"fewer than {min_points} valid masked depth pixels")
        indices = np.linspace(0, len(rows) - 1, min(len(rows), 16384), dtype=int)
        rows, columns = rows[indices], columns[indices]
        pixels = np.column_stack((columns, rows, np.ones(len(rows))))
        points = (pixels @ np.linalg.inv(intrinsic).T) * depth[rows, columns, None]
        return points, pose(calibration["world_from_camera"])
    except (KeyError, TypeError, ValueError, np.linalg.LinAlgError) as exc:
        raise ToolError(f"Cannot project SAM3 mask to 3D: {exc}") from exc


def measured_joints(obs, context, joint_map):
    try:
        positions = dict(zip(context["joint_ids"], obs["joint_position"], strict=True))
        values = {name: float(positions[joint_id]) for name, joint_id in joint_map.items()}
        if not np.isfinite(list(values.values())).all():
            raise ValueError("joint positions must be finite")
        return values
    except (KeyError, TypeError, ValueError) as exc:
        raise ToolError(f"Missing or invalid measured joints: {exc}") from exc
