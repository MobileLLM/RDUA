"""MuJoCo interactive-viewer operations."""

from __future__ import annotations

import math
import os
import sys
import time
from typing import Any

from ...core.spatial import rotate_vec
from ..base import BaseViewer


class MujocoViewer(BaseViewer):
    """Own the optional MuJoCo interactive viewer and its lifecycle."""

    def __init__(self, *, enabled: bool = True) -> None:
        """Initialize an optional viewer without allocating native resources."""
        self._enabled = enabled
        self._viewer: Any | None = None

    def launch(self, model: Any, data: Any, main_camera: Any | None = None) -> Any:
        """Launch the passive viewer when enabled and no viewer is active."""
        if not self._enabled or self._viewer is not None:
            return self._viewer
        try:
            self._configure_glfw_platform()
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(model, data)
            if main_camera is not None:
                position, quaternion = main_camera.local_pose
                forward_x, forward_y, forward_z = rotate_vec(
                    quaternion, (1.0, 0.0, 0.0)
                )
                with self._viewer.lock():
                    self._viewer.cam.lookat[:] = (
                        position[0] + forward_x,
                        position[1] + forward_y,
                        position[2] + forward_z,
                    )
                    self._viewer.cam.azimuth = math.degrees(math.atan2(forward_y, forward_x))
                    self._viewer.cam.elevation = math.degrees(math.asin(max(-1.0, min(1.0, forward_z))))
                    self._viewer.cam.distance = 1.0
        except Exception:
            self._viewer = None
        return self._viewer

    def sync(self, viewer: Any | None = None) -> bool:
        """Synchronize a viewer and release the managed viewer after failure."""
        active_viewer = self._viewer if viewer is None else viewer
        if active_viewer is None:
            return False
        try:
            if hasattr(active_viewer, "is_running") and not active_viewer.is_running():
                self.close(active_viewer)
                return False
            active_viewer.sync()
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
            self._wait_for_shutdown(active_viewer)
        except Exception:
            pass
        if active_viewer is self._viewer:
            self._viewer = None

    @staticmethod
    def _configure_glfw_platform() -> None:
        """Prefer X11 over Wayland when both displays are available on Linux."""
        if sys.platform != "linux" or not os.environ.get("WAYLAND_DISPLAY"):
            return
        if not os.environ.get("DISPLAY"):
            return
        if os.environ.get("MUJOCO_GLFW_PLATFORM", "x11").lower() != "x11":
            return
        import glfw

        glfw.init_hint(glfw.PLATFORM, glfw.PLATFORM_X11)

    @staticmethod
    def _wait_for_shutdown(viewer: Any, timeout_sec: float = 1.0) -> None:
        """Wait for MuJoCo's passive GUI thread before native teardown begins."""
        get_sim_ref = getattr(viewer, "_sim", None)
        if not callable(get_sim_ref):
            return
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if get_sim_ref() is None:
                return
            time.sleep(0.01)
