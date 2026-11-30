"""Shared spaces and packing for world-frame task pose observations."""

from __future__ import annotations

from collections.abc import Sequence

from gymnasium import spaces
import numpy as np


def frame_space() -> spaces.Box:
    """Declare a float32 [x, y, z, qw, qx, qy, qz] world frame."""
    return spaces.Box(np.array([-np.inf] * 3 + [-1.] * 4, dtype=np.float32),
                      np.array([np.inf] * 3 + [1.] * 4, dtype=np.float32))


def frame_array(position: Sequence[float], quaternion: Sequence[float]) -> np.ndarray:
    """Pack a world position in metres and a WXYZ quaternion as float32."""
    return np.asarray([*position, *quaternion], dtype=np.float32)
