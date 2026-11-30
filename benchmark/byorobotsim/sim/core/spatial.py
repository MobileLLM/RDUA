"""Quaternion and rigid-transform helpers shared across the simulation pipeline."""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from .types import Quat, Transform, Vec3


IDENTITY_QUAT: Quat = (1.0, 0.0, 0.0, 0.0)
IDENTITY_TRANSFORM: Transform = ((0.0, 0.0, 0.0), IDENTITY_QUAT)


def quat_mul(a: Quat, b: Quat) -> Quat:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_inv(q: Quat) -> Quat:
    w, x, y, z = q
    norm = w * w + x * x + y * y + z * z
    if norm <= 1e-12:
        return IDENTITY_QUAT
    return (w / norm, -x / norm, -y / norm, -z / norm)


def rotate_vec(q: Quat, v: Vec3) -> Vec3:
    value = (0.0, v[0], v[1], v[2])
    rotated = quat_mul(quat_mul(q, value), quat_inv(q))
    return (rotated[1], rotated[2], rotated[3])


def quat_from_axis_angle(axis: Sequence[float], angle_rad: float) -> Quat:
    ax, ay, az = axis
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm <= 1e-12:
        return IDENTITY_QUAT
    ax, ay, az = ax / norm, ay / norm, az / norm
    half = angle_rad * 0.5
    scale = math.sin(half)
    return (math.cos(half), ax * scale, ay * scale, az * scale)


def quat_from_two_vectors(
    source: Sequence[float], target: Sequence[float]
) -> Quat:
    """Return the shortest rotation mapping one non-zero vector to another."""
    sx, sy, sz = (float(value) for value in source)
    tx, ty, tz = (float(value) for value in target)
    source_norm = math.sqrt(sx * sx + sy * sy + sz * sz)
    target_norm = math.sqrt(tx * tx + ty * ty + tz * tz)
    if source_norm <= 1e-12 or target_norm <= 1e-12:
        raise ValueError("Rotation vectors must be non-zero")
    sx, sy, sz = sx / source_norm, sy / source_norm, sz / source_norm
    tx, ty, tz = tx / target_norm, ty / target_norm, tz / target_norm
    dot = max(-1.0, min(1.0, sx * tx + sy * ty + sz * tz))
    if dot >= 1.0 - 1e-12:
        return IDENTITY_QUAT
    if dot <= -1.0 + 1e-12:
        if abs(sx) <= abs(sy) and abs(sx) <= abs(sz):
            axis = (0.0, -sz, sy)
        elif abs(sy) <= abs(sz):
            axis = (-sz, 0.0, sx)
        else:
            axis = (-sy, sx, 0.0)
        return quat_from_axis_angle(axis, math.pi)

    cross = (
        sy * tz - sz * ty,
        sz * tx - sx * tz,
        sx * ty - sy * tx,
    )
    quaternion = (1.0 + dot, *cross)
    norm = math.sqrt(sum(value * value for value in quaternion))
    return tuple(value / norm for value in quaternion)  # type: ignore[return-value]


def quat_from_rotation_matrix(matrix: Sequence[Sequence[float]]) -> Quat:
    """Convert a proper 3-by-3 rotation matrix to a unit quaternion."""
    values = tuple(tuple(float(value) for value in row) for row in matrix)
    if len(values) != 3 or any(len(row) != 3 for row in values):
        raise ValueError("Rotation matrix must be 3 by 3")
    m00, m01, m02 = values[0]
    m10, m11, m12 = values[1]
    m20, m21, m22 = values[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = (
            0.25 * scale,
            (m21 - m12) / scale,
            (m02 - m20) / scale,
            (m10 - m01) / scale,
        )
    elif m00 > m11 and m00 > m22:
        scale = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        quaternion = (
            (m21 - m12) / scale,
            0.25 * scale,
            (m01 + m10) / scale,
            (m02 + m20) / scale,
        )
    elif m11 > m22:
        scale = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        quaternion = (
            (m02 - m20) / scale,
            (m01 + m10) / scale,
            0.25 * scale,
            (m12 + m21) / scale,
        )
    else:
        scale = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        quaternion = (
            (m10 - m01) / scale,
            (m02 + m20) / scale,
            (m12 + m21) / scale,
            0.25 * scale,
        )
    norm = math.sqrt(sum(value * value for value in quaternion))
    return tuple(value / norm for value in quaternion)  # type: ignore[return-value]


def principal_inertia_frame(
    inertia: Sequence[float],
) -> tuple[Vec3, Quat]:
    """Diagonalize a six-value symmetric inertia tensor."""
    if len(inertia) != 6:
        raise ValueError("Inertia tensor must contain six values")
    ixx, ixy, ixz, iyy, iyz, izz = (float(value) for value in inertia)
    matrix = np.array(
        ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz)), dtype=float
    )
    eigenvalues, eigenvectors = np.linalg.eigh(matrix)
    if np.any(eigenvalues <= 0.0):
        raise ValueError("Inertia tensor must be positive definite")
    if np.linalg.det(eigenvectors) < 0.0:
        eigenvectors[:, -1] *= -1.0
    return (
        tuple(float(value) for value in eigenvalues),
        quat_from_rotation_matrix(eigenvectors),
    )


def pose_from_look_at(
    position: Vec3,
    target: Vec3,
    up: Vec3 = (0.0, 0.0, 1.0),
) -> tuple[Vec3, Quat]:
    """Return a pose whose local +X axis looks at a world-space target."""
    forward = _normalized(
        (
            target[0] - position[0],
            target[1] - position[1],
            target[2] - position[2],
        ),
        "Camera position and target must be distinct",
    )
    up_vector = _normalized(up, "Camera up vector must be non-zero")
    left = _cross(up_vector, forward)
    if math.sqrt(sum(value * value for value in left)) <= 1e-12:
        raise ValueError("Camera up vector must not be parallel to its view direction")
    left = _normalized(left, "Camera frame could not be constructed")
    corrected_up = _cross(forward, left)
    matrix = (
        (forward[0], left[0], corrected_up[0]),
        (forward[1], left[1], corrected_up[1]),
        (forward[2], left[2], corrected_up[2]),
    )
    return position, quat_from_rotation_matrix(matrix)


def _normalized(values: Sequence[float], error: str) -> Vec3:
    x, y, z = (float(value) for value in values)
    norm = math.sqrt(x * x + y * y + z * z)
    if norm <= 1e-12:
        raise ValueError(error)
    return (x / norm, y / norm, z / norm)


def _cross(first: Vec3, second: Vec3) -> Vec3:
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def compose_transform(pos_a: Vec3, quat_a: Quat, pos_b: Vec3, quat_b: Quat) -> tuple[Vec3, Quat]:
    offset = rotate_vec(quat_a, pos_b)
    return (
        (pos_a[0] + offset[0], pos_a[1] + offset[1], pos_a[2] + offset[2]),
        quat_mul(quat_a, quat_b),
    )


def transform_point(pos: Vec3, quat: Quat, local: Vec3) -> Vec3:
    rotated = rotate_vec(quat, local)
    return (pos[0] + rotated[0], pos[1] + rotated[1], pos[2] + rotated[2])
