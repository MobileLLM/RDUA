"""MuJoCo-specific conversion for engine-neutral camera poses."""

from __future__ import annotations

from ...core.spatial import compose_transform, quat_from_rotation_matrix
from ...core.types import Transform


_NEUTRAL_TO_MUJOCO_CAMERA = quat_from_rotation_matrix(
    (
        (0.0, 0.0, -1.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
    )
)


def camera_pose(pose: Transform) -> Transform:
    """Convert neutral +X-forward camera pose into MuJoCo's -Z-forward frame."""
    return compose_transform(
        *pose,
        (0.0, 0.0, 0.0),
        _NEUTRAL_TO_MUJOCO_CAMERA,
    )


__all__ = ["camera_pose"]
