"""Fixed-suite simulator service; submitted controller Python never runs on the host."""

from __future__ import annotations

from dataclasses import asdict
import json
import os
from pathlib import Path
import socket
import socketserver
from threading import Event, Lock, Thread
import traceback
from typing import Any

import numpy as np

from ..sandbox import Sandbox

from ..task_suite import TaskSuite
from ..config import CONTROL_TIMESTEP, RunConfig
from ..cli.events import ProgressCallback, emit
from ..protocol.wire import encode, json_measurements, receive, send


class _RequestError(ValueError):
    """Carry an agent-visible request error without host exception details."""


def _write_json(path: Path, value: Any) -> None:
    """Record a private request or measured result using finite JSON."""
    path.write_text(json.dumps(value, default=encode, allow_nan=False, indent=2) + "\n", encoding="utf-8")


class SimulationEpisode:
    """Own one connection's native environment, accounting, and terminal result."""

    def __init__(self, service: SimulationService) -> None:
        """Start with no episode or native rendering resources."""
        self.service = service
        self.env: Any = None
        self.result: dict[str, Any] | None = None
        self.info: dict[str, Any] = {}
        self.directory: Path | None = None
        self.actions: Any = None
        self.steps = 0
        self.reward = 0.0
        self.peak_effort = 0.0
        self.task: str | None = None
        self.seed: int | None = None
        self.trial: int | None = None
        self.terminated = False
        self.truncated = False

    def finish(self, reason: str) -> dict[str, Any] | None:
        """Cache one terminal result before environment resources are released."""
        if self.directory is None:
            return None
        if self.result is None:
            measured = self.env is not None and bool(self.info)
            result = json_measurements({
                "task": self.task, "trial": self.trial, "seed": self.seed,
                "reward": self.reward if measured else None,
                "success": bool(self.info.get("success", False)) if measured else None,
                "failure": bool(self.info.get("failure", False)) if measured else None,
                "metrics": self.service.suite.metrics(self.info) if measured else None,
                "steps": self.steps, "simulated_seconds": self.steps * CONTROL_TIMESTEP,
                "peak_joint_effort": self.peak_effort if measured else None,
                "terminated": self.terminated, "truncated": self.truncated, "stop_reason": reason,
                "completed": reason in {"success", "reset_success", "failure", "terminated", "truncated"},
            })
            _write_json(self.directory / "result.json", result)
            emit(self.service.on_progress, "trial_finished", **result)
            # Detailed evaluator fields stay in private host diagnostics.
            if self.service.config.input_type == "rgbd":
                result.pop("metrics", None)
            self.result = result
        return self.result

    def release(self, reason: str) -> dict[str, Any] | None:
        """Finalize the episode and free its files and native resources on their owning thread."""
        try:
            return self.finish(reason)
        finally:
            try:
                if self.env is not None:
                    self.env.close()
            finally:
                self.env = None
                if self.actions is not None:
                    self.actions.close()
                    self.actions = None

    def reset(self, request: dict[str, Any]) -> dict[str, Any]:
        """Consume one shared reset budget entry, validate YAML, and construct a fixed task."""
        owner = self.service
        if owner.trials >= owner.config.max_trials:
            raise _RequestError("trial_budget_exhausted")
        previous = self.release("reset_early")
        self.__init__(owner)
        owner.trials += 1
        self.trial = owner.trials
        self.seed = owner.config.trial_seeds[(self.trial - 1) % len(owner.config.trial_seeds)]
        self.directory = owner.sandbox.private / "trials" / f"{self.trial:04d}"
        self.directory.mkdir(parents=True)
        _write_json(self.directory / "request.json", {**request, "seed": self.seed, "trial": self.trial})
        task = request["task"]
        emit(owner.on_progress, "trial_started", trial=self.trial, seed=self.seed,
             task=task if isinstance(task, str) and task in owner.tasks else "invalid task")
        if not isinstance(task, str) or task not in owner.tasks:
            self.finish("invalid_task")
            raise _RequestError("invalid_task")
        self.task = task
        try:
            hardware = owner.hardware.write_candidate(self.directory, request["robots"], request["mount"])
            self.env = owner.suite.make_environment(task, hardware, self.directory / "mount.yaml", self.seed)
            observation, self.info = self.env.reset(seed=self.seed)
            if owner.config.input_type == "rgbd":
                observation = owner.suite.agent_observation(self.env, observation)
            self.actions = (self.directory / "actions.jsonl").open("wb")
            context = owner.suite.controller_context(self.env, self.seed)
            emit(owner.on_progress, "trial_ready", trial=self.trial, task=task, seed=self.seed,
                 steps=0, simulated_seconds=0, reward=0.0)
            if self.info.get("success") or self.info.get("failure"):
                self.finish("reset_success" if self.info.get("success") else "failure")
            reply = {"observation": observation, "context": context, "seed": self.seed,
                     "trial": self.trial, "done": self.result is not None}
            if self.result is not None:
                reply["result"] = self.result
            if previous is not None:
                reply["previous_result"] = previous
            return reply
        except Exception:
            self.release("setup_error")
            raise

    def step(self, request: dict[str, Any]) -> dict[str, Any]:
        """Execute one bounded action and return evaluator results only at completion."""
        if self.result is not None:
            raise _RequestError("episode_finished")
        if self.env is None:
            raise _RequestError("no_active_episode")
        action = request["action"]
        spaces = self.env.action_space.spaces
        if not isinstance(action, dict) or set(action) != set(spaces):
            raise _RequestError("invalid_action")
        try:
            action = {key: np.asarray(value, dtype=spaces[key].dtype) for key, value in action.items()}
            valid = all(np.isfinite(value).all() for value in action.values()) and self.env.action_space.contains(action)
        except (TypeError, ValueError, OverflowError):
            valid = False
        if not valid:
            raise _RequestError("invalid_action")
        send(self.actions, {"step": self.steps + 1, "action": action})
        try:
            observation, reward, self.terminated, self.truncated, self.info = self.env.step(action)
            self.steps += 1
            self.reward += float(reward)
            emit(self.service.on_progress, "trial_step", trial=self.trial, task=self.task, seed=self.seed,
                 steps=self.steps, simulated_seconds=self.steps * CONTROL_TIMESTEP, reward=self.reward)
            self.peak_effort = max(self.peak_effort, float(np.max(np.abs(observation["joint_effort"]), initial=0)))
            horizon = self.steps >= round(self.service.config.episode_seconds / CONTROL_TIMESTEP)
            self.truncated = self.truncated or horizon
            if self.info.get("success") or self.info.get("failure") or self.terminated or self.truncated:
                reason = ("success" if self.info.get("success") else "failure" if self.info.get("failure")
                          else "terminated" if self.terminated else "truncated")
                self.finish(reason)
            diagnostics = {"time_sec": self.steps * CONTROL_TIMESTEP}
            if self.service.config.input_type == "rgbd":
                observation = self.service.suite.agent_observation(self.env, observation)
            else:
                diagnostics["contacts"] = [asdict(contact) for contact in self.env.runtime.contacts()]
            reply = {
                "observation": observation, "done": self.result is not None, "horizon_reached": horizon,
                "diagnostics": diagnostics,
            }
            if self.result is not None:
                reply["result"] = self.result
            return reply
        except Exception:
            self.finish("physics_error")
            raise

    def dispatch(self, request: Any) -> dict[str, Any]:
        """Accept only the documented operation and its exact fixed payload fields."""
        fields = {"reset": {"op", "task", "robots", "mount"}, "step": {"op", "action"},
                  "render": {"op", "camera"}, "rgbd": {"op", "camera"},
                  "observe": {"op"}, "close": {"op"}}
        if not isinstance(request, dict) or not isinstance(request.get("op"), str):
            raise _RequestError("invalid_request")
        operation = request["op"]
        if operation not in fields or set(request) != fields[operation]:
            raise _RequestError("invalid_request")
        if operation == "reset":
            return self.reset(request)
        if operation == "step":
            return self.step(request)
        if operation == "close":
            return {"done": True, "result": self.release("closed_early")}
        if self.env is None:
            raise _RequestError("no_active_episode")
        if operation == "observe":
            if self.service.config.input_type != "rgbd":
                raise _RequestError("rgbd_mode_required")
            return {"observation": self.service.suite.agent_observation(self.env, self.env.observe())}
        camera = request["camera"]
        if not isinstance(camera, str) or camera not in self.service.cameras:
            raise _RequestError("invalid_camera")
        frame = self.env.runtime.capture_camera(camera)
        if operation == "rgbd":
            if self.service.config.input_type != "rgbd":
                raise _RequestError("rgbd_mode_required")
            from ..protocol.rgbd import camera_observation

            return {"frame": camera_observation(frame)}
        return {"rgb": frame.rgb}


class _UnixServer(socketserver.ThreadingUnixStreamServer):
    """Own joinable connection threads so shutdown releases native environments."""

    daemon_threads = False
    block_on_close = True


class SimulationService:
    """Serve one run's selected tasks, trial budget, and episode-level feedback."""

    def __init__(
        self, config: RunConfig, sandbox: Sandbox, suite: TaskSuite, *,
        on_progress: ProgressCallback | None = None,
    ) -> None:
        """Use the same validated assignment as the final evaluator."""
        self.config = config
        self.on_progress = on_progress
        self.sandbox = sandbox
        self.suite = suite
        self.tasks = suite.tasks
        self.hardware = suite.hardware
        self.cameras = suite.cameras
        self.main_camera = suite.main_camera
        self.path = sandbox.sockets / "simulator.sock"
        self.trials = 0
        self.lock = Lock()
        self.stopped = Event()
        self.connection_lock = Lock()
        self.connections: set[socket.socket] = set()
        self.server: _UnixServer | None = None
        self.thread: Thread | None = None

    def start(self) -> SimulationService:
        """Bind the scoped Unix socket and start host request handling."""
        if self.server is not None or self.stopped.is_set():
            raise RuntimeError("Trial service cannot be started twice")
        owner = self

        class Handler(socketserver.StreamRequestHandler):
            """Keep simulation and rendering cleanup on each connection's owning thread."""

            def handle(self) -> None:
                """Read bounded requests, serialize native operations, and sanitize exceptions."""
                episode = SimulationEpisode(owner)
                with owner.connection_lock:
                    owner.connections.add(self.connection)
                try:
                    while not owner.stopped.is_set():
                        try:
                            request = receive(self.rfile)
                        except EOFError:
                            return
                        except (ValueError, TypeError, OverflowError, RecursionError):
                            send(self.wfile, {"error": "invalid_protocol_message"})
                            return
                        with owner.lock:
                            if owner.stopped.is_set():
                                return
                            try:
                                reply = episode.dispatch(request)
                            except _RequestError as exc:
                                reply = {"error": str(exc)}
                            except Exception:
                                with (owner.sandbox.private / "trial-service-errors.log").open("a") as log:
                                    traceback.print_exc(file=log)
                                reply = {"error": "invalid_candidate_or_physics_error"}
                            if episode.result is not None and "error" in reply:
                                reply.update(done=True, result=episode.result)
                            send(self.wfile, reply)
                        if isinstance(request, dict) and request.get("op") == "close" and "error" not in reply:
                            return
                except (EOFError, OSError, ValueError):
                    pass
                finally:
                    try:
                        with owner.lock:
                            try:
                                episode.release("service_closed" if owner.stopped.is_set() else "disconnected")
                            except Exception:
                                with (owner.sandbox.private / "trial-service-errors.log").open("a") as log:
                                    traceback.print_exc(file=log)
                    finally:
                        with owner.connection_lock:
                            owner.connections.discard(self.connection)

        descriptor = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            self.server = _UnixServer(f"/proc/self/fd/{descriptor}/{self.path.name}", Handler)
        finally:
            os.close(descriptor)
        try:
            os.chmod(self.path, 0o600)
            self.thread = Thread(target=self.server.serve_forever, kwargs={"poll_interval": .05}, daemon=True)
            self.thread.start()
        except BaseException:
            self.server.server_close()
            self.server = None
            self.path.unlink(missing_ok=True)
            raise
        return self

    def close(self) -> None:
        """Revoke the endpoint, unblock clients, and join every handler before returning."""
        self.stopped.set()
        if self.server is None:
            return
        self.server.shutdown()
        with self.connection_lock:
            connections = tuple(self.connections)
        for connection in connections:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.server.server_close()
        if self.thread is not None:
            self.thread.join()
        self.path.unlink(missing_ok=True)
        self.server = None

    def __enter__(self) -> SimulationService:
        """Start the service for a bounded host scope."""
        return self.start()

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        """Release endpoints and native environments on success, failure, or interruption."""
        self.close()
