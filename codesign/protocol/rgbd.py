"""Numeric RGB-D captures and projection helpers, with no simulator dependencies."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np


def camera_observation(frame: Any) -> dict[str, Any]:
    """Export only pixels and optical calibration from a native camera capture."""
    if frame.depth_m is None or frame.intrinsics is None or frame.camera_to_world is None:
        raise RuntimeError("RGB-D capture requires depth and optical calibration")
    depth = np.asarray(frame.depth_m, dtype=np.float32)
    valid = np.isfinite(depth) & (depth > frame.near_m) & (depth < frame.far_m)
    return {
        "rgb": np.asarray(frame.rgb, dtype=np.uint8),
        "depth_m": np.where(valid, depth, 0).astype(np.float32),
        "valid_depth": valid,
        "intrinsics": np.asarray(frame.intrinsics, dtype=np.float64),
        "camera_to_world": np.asarray(frame.camera_to_world, dtype=np.float64),
        "near_m": float(frame.near_m), "far_m": float(frame.far_m),
        "time_sec": float(frame.time_sec),
    }


def load_capture(directory: str | Path) -> dict[str, Any]:
    """Read an exported RGB-D view without executable NumPy object formats."""
    from PIL import Image

    root = Path(directory)
    calibration = json.loads((root / "calibration.json").read_text(encoding="utf-8"))
    with Image.open(root / "rgb.png") as image:
        rgb = np.asarray(image.convert("RGB"))
    depth = np.load(root / "depth.npy", allow_pickle=False)
    return {
        **calibration, "rgb": rgb, "depth_m": depth,
        "valid_depth": depth > 0,
        "intrinsics": np.asarray(calibration["intrinsics"]),
        "camera_to_world": np.asarray(calibration["camera_to_world"]),
    }


def point_cloud(frame: dict[str, Any], *, stride: int = 1) -> tuple[np.ndarray, np.ndarray]:
    """Project valid axial depths to world XYZ and return corresponding RGB values."""
    if type(stride) is not int or stride < 1:
        raise ValueError("stride must be a positive integer")
    depth = np.asarray(frame["depth_m"])[::stride, ::stride]
    rows, columns = np.indices(depth.shape)
    pixels = np.stack((columns * stride, rows * stride, np.ones_like(rows)), axis=-1)
    optical = (pixels @ np.linalg.inv(frame["intrinsics"]).T) * depth[..., None]
    transform = np.asarray(frame["camera_to_world"])
    world = optical @ transform[:3, :3].T + transform[:3, 3]
    valid = np.asarray(frame["valid_depth"])[::stride, ::stride] & np.isfinite(depth) & (depth > 0)
    return world[valid], np.asarray(frame["rgb"])[::stride, ::stride][valid]
