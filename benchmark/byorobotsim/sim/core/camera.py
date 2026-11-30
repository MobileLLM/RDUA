"""Engine-neutral task-camera declarations."""

from __future__ import annotations

from dataclasses import dataclass

from .types import Transform


@dataclass(frozen=True)
class CameraSpec:
    """One perspective camera expressed in its parent frame."""

    id: str
    local_pose: Transform
    vertical_fov_rad: float
    resolution: tuple[int, int]
    near_m: float
    far_m: float
    depth: bool = False

    def __post_init__(self) -> None:
        """Validate stable identity and perspective projection parameters."""
        if not self.id:
            raise ValueError("Camera ID must not be empty")
        if not 0.0 < self.vertical_fov_rad < 3.141592653589793:
            raise ValueError(f"Camera '{self.id}' field of view is invalid")
        if self.resolution[0] <= 0 or self.resolution[1] <= 0:
            raise ValueError(f"Camera '{self.id}' resolution must be positive")
        if self.near_m <= 0.0 or self.far_m <= self.near_m:
            raise ValueError(f"Camera '{self.id}' clipping range is invalid")
        if not isinstance(self.depth, bool):
            raise ValueError(f"Camera '{self.id}' depth flag must be boolean")


@dataclass(frozen=True)
class MountedCamera(CameraSpec):
    """A camera resolved onto one physical robot link for simulation."""

    parent_link_id: str = ""

    def __post_init__(self) -> None:
        """Validate the camera projection and resolved physical-link parent."""
        super().__post_init__()
        if not self.parent_link_id:
            raise ValueError(f"Robot camera '{self.id}' parent link must not be empty")


__all__ = ["CameraSpec", "MountedCamera"]
