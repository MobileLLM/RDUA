"""Controller-side Gymnasium facade for an isolated benchmark process."""

import os
from pathlib import Path
import socket
import subprocess
import sys
import math
import tempfile

import gymnasium as gym
import numpy as np

from .protocol import receive, send


class RemoteEnvironment:
    def __init__(self, *, python=sys.executable, options, timeout=180, worker=None,
                 adapter="evaluation.workers.libero_pro:LiberoEnvironment"):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Worker timeout must be finite and positive")
        self._request_id = 0
        self._finished = False
        self._temporary = tempfile.TemporaryDirectory(prefix="mobilize-benchmark-")
        self._connection, child = socket.socketpair()
        self._connection.settimeout(timeout)
        self._process = None
        self._closed = False
        command = ([str(python), str(worker), "--fd", str(child.fileno())] if worker else
                   [str(python), "-m", "evaluation.workers.server", "--adapter", adapter,
                    "--fd", str(child.fileno())])
        environment = os.environ.copy()
        environment.setdefault("MUJOCO_GL", "egl")
        try:
            self._process = subprocess.Popen(
                command,
                pass_fds=(child.fileno(),), env=environment, cwd=Path(__file__).resolve().parents[2],
            )
            child.close()
            reply = self._request("initialize", options=dict(options), asset_directory=self._temporary.name)
            self.resolved_config = reply.get("resolved_config")
            self.context = reply["context"]
            self.robot_description = reply["robot_description"]
            self.obstacles = reply.get("obstacles")
            self.action_space = gym.spaces.Dict({
                robot: gym.spaces.Box(np.asarray(spec["low"], dtype=spec["dtype"]),
                                      np.asarray(spec["high"], dtype=spec["dtype"]), dtype=spec["dtype"])
                for robot, spec in self.context["actions"].items()
            })
            self.initial_observation = reply["observation"]
            self.initial_info = reply["info"]
            self._finished = bool(self.initial_info.get("success") or self.initial_info.get("failure"))
        except BaseException:
            child.close()
            self.close()
            raise

    def _request(self, operation, **arguments):
        try:
            self._request_id += 1
            send(self._connection, {"id": self._request_id, "operation": operation, **arguments})
            reply = receive(self._connection)
        except (OSError, EOFError) as exc:
            raise RuntimeError(f"Simulator worker failed or timed out during {operation}; see its stderr") from exc
        if reply.get("id") != self._request_id:
            raise RuntimeError("Simulator response id does not match request")
        if reply.get("status") == "error":
            error = reply["error"]
            raise RuntimeError("Simulator worker: " + error["message"] + "\n" + error.get("traceback", ""))
        if reply.get("status") != "ok" or not isinstance(reply.get("result"), dict):
            raise RuntimeError("Invalid simulator response")
        return reply["result"]

    def step(self, action):
        if self._closed or self._finished:
            raise RuntimeError("Cannot step a closed or finished episode")
        if not self.action_space.contains(action):
            raise ValueError("Action is outside the benchmark action space")
        try:
            reply = self._request("step", action=action)
        except BaseException:
            self.close()
            raise
        self._finished = bool(reply["terminated"] or reply["truncated"] or
                              reply["info"].get("success") or reply["info"].get("failure"))
        return (reply["observation"], reply["reward"], reply["terminated"],
                reply["truncated"], reply["info"])

    def close(self):
        if self._closed:
            return
        self._closed = True
        # EOF asks the worker to close its environment in finally. Bound shutdown
        # even when rendering or native simulation code is stuck.
        self._connection.close()
        if self._process is not None:
            try:
                self._process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._process.terminate()
                try:
                    self._process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self._process.kill()
                    self._process.wait()
        self._temporary.cleanup()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
