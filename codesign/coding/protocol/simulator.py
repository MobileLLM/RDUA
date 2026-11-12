"""Public socket client for host simulation and terminal evaluator feedback."""

from __future__ import annotations

from collections.abc import Mapping
import os
from pathlib import Path
import random
import socket
from typing import Any

import numpy as np

if __package__:
    from .wire import receive, send
    from .context import PlannerAssets
else:
    from codesign_protocol import receive, send
    from planning_context import PlannerAssets


class Simulator:
    """Run fixed-suite trials; keep planner assets and final results in the client."""

    def __init__(self, path: str = "/run/codesign/simulator.sock") -> None:
        """Connect to the scoped simulator endpoint, including long host-side paths."""
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        destination = Path(path).absolute()
        descriptor = None
        try:
            if len(str(destination).encode()) >= 100:
                descriptor = os.open(destination.parent, os.O_RDONLY | os.O_DIRECTORY)
                path = f"/proc/self/fd/{descriptor}/{destination.name}"
            self.socket.connect(path)
        except BaseException:
            self.socket.close()
            raise
        finally:
            if descriptor is not None:
                os.close(descriptor)
        self.stream = self.socket.makefile("rwb")
        self.context: dict[str, Any] | None = None
        self.last_result: dict[str, Any] | None = None
        self.previous_result: dict[str, Any] | None = None
        self.done = False
        self.closed = False
        self._assets = PlannerAssets()

    def _request(self, operation: str, **payload: Any) -> dict[str, Any]:
        """Exchange one request and expose the service's sanitized error code."""
        if self.closed:
            raise RuntimeError("Simulator connection is closed")
        send(self.stream, {"op": operation, **payload})
        reply = receive(self.stream)
        if not isinstance(reply, dict):
            raise ValueError("Invalid simulator reply")
        if reply.get("result") is not None:
            self.last_result = reply["result"]
        self.done = reply.get("done", self.done)
        if "error" in reply:
            raise RuntimeError(reply["error"])
        return reply

    def _unpack_context(self, context: dict[str, Any]) -> dict[str, Any]:
        """Materialize the host's portable geometry for an independent local planner."""
        return self._assets.unpack(context)

    def reset(self, task: str, design: str | Path = "/work/design") -> Mapping[str, Any]:
        """Submit local hardware YAML and start the next budgeted, host-seeded trial."""
        root = Path(design)
        paths = sorted(root.glob("robot_*.yaml"))
        if (root / "robot.yaml").exists():
            paths.insert(0, root / "robot.yaml")
        reply = self._request(
            "reset", task=task, mount=(root / "mount.yaml").read_text(encoding="utf-8"),
            robots={path.name: path.read_text(encoding="utf-8") for path in paths},
        )
        self.previous_result = reply.get("previous_result")
        self.context = self._unpack_context(reply["context"])
        self.last_result = reply.get("result")
        random.seed(reply["seed"])
        np.random.seed(reply["seed"] % (2**32))
        return reply["observation"]

    def step(self, action: Mapping[str, np.ndarray]) -> dict[str, Any]:
        """Advance one control interval, including evaluator results only when done."""
        return self._request("step", action=action)

    def render(self, camera: str | None = None) -> np.ndarray:
        """Return RGB pixels from an authored camera without advancing physics."""
        if camera is None:
            camera = None if self.context is None else self.context.get("main_camera")
        return self._request("render", camera=camera)["rgb"]

    def observe(self) -> Mapping[str, Any]:
        """Read current RGB-D and robot state without advancing physics or consuming a reset."""
        return self._request("observe")["observation"]

    def render_rgbd(self, camera: str | None = None) -> dict[str, Any]:
        """Capture RGB, axial metric depth and optical calibration for one declared camera."""
        if camera is None:
            camera = None if self.context is None else self.context.get("main_camera")
        return self._request("rgbd", camera=camera)["frame"]

    def close(self) -> dict[str, Any] | None:
        """Finalize an active episode and return its cached result on repeated close calls."""
        if self.closed:
            return self.last_result
        try:
            self._request("close")
        finally:
            self.closed = True
            try:
                self.stream.close()
            finally:
                try:
                    self.socket.close()
                finally:
                    self._assets.close()
        return self.last_result

    def __enter__(self) -> Simulator:
        """Use the simulator as a context manager for reliable connection cleanup."""
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        """Release the episode without obscuring an existing controller error."""
        try:
            self.close()
        except (EOFError, OSError, ValueError, RuntimeError):
            if exc_type is None:
                raise
