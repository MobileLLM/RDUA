"""SAPIEN interactive viewer creation and synchronization."""

from __future__ import annotations

import math
from typing import Any

from ...core.spatial import rotate_vec
from ..base import BaseViewer


class SapienViewer(BaseViewer):
    """Own the optional SAPIEN interactive viewer and its lifecycle."""

    def __init__(self, *, enabled: bool = True) -> None:
        """Initialize an optional viewer without allocating native resources."""
        self._enabled = enabled
        self._viewer: Any | None = None

    def launch(self, scene: Any, main_camera: Any | None = None) -> Any:
        """Create and frame the viewer when it is enabled and not already active."""
        if not self._enabled or self._viewer is not None:
            return self._viewer
        viewer = scene.create_viewer()
        try:
            if main_camera is not None:
                position, quaternion = main_camera.local_pose
                forward_x, forward_y, forward_z = rotate_vec(
                    quaternion, (1.0, 0.0, 0.0)
                )
                viewer.set_camera_xyz(*position)
                viewer.set_camera_rpy(
                    r=0.0,
                    p=math.atan2(forward_z, math.hypot(forward_x, forward_y)),
                    y=-math.atan2(forward_y, forward_x),
                )
        except Exception:
            try:
                viewer.close()
            except Exception:
                pass
            raise
        self._viewer = viewer
        return self._viewer

    def sync(self, scene: Any, viewer: Any | None = None) -> bool:
        """Render a frame and discard the managed viewer after a failure."""
        active_viewer = self._viewer if viewer is None else viewer
        if active_viewer is None:
            return False
        try:
            if active_viewer.closed:
                self.close(active_viewer)
                return False
            scene.update_render()
            active_viewer.render()
            if active_viewer.closed:
                self.close(active_viewer)
                return False
            return True
        except Exception:
            self.close(active_viewer)
            return False

    def close(self, viewer: Any | None = None) -> None:
        """Close a viewer and clear it when it is the managed viewer."""
        active_viewer = self._viewer if viewer is None else viewer
        if active_viewer is None:
            return
        try:
            active_viewer.close()
        except Exception:
            pass
        if active_viewer is self._viewer:
            self._viewer = None

    @property
    def is_running(self) -> bool:
        """Return whether the managed viewer remains open."""
        return self._viewer is not None and not self._viewer.closed
