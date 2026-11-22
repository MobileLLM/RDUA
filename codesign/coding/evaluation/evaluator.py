"""Own final submission freezing, offline episodes, videos, and reports for one run."""

from __future__ import annotations

from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from datetime import datetime
from functools import partial
from hashlib import sha256
import json
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import stat
import tempfile
from threading import Event
import time
import traceback
from typing import Any
from zoneinfo import ZoneInfo

import imageio.v2 as imageio
import numpy as np
import yaml

from benchmark.byorobotsim.evaluation.runner import run_episode

from ..config import CONTROL_TIMESTEP, RunConfig
from ..cli.events import ProgressCallback, emit
from ..protocol.wire import json_measurements
from ..task_suite import TaskSuite
from .controller import IsolatedController
from .cost import estimate_token_cost
from .trials import count_trials


def _timed_call(timings: dict[str, float], phase: str, function: Any, *args: Any, **kwargs: Any) -> Any:
    """Accumulate wall time, including failed calls, without changing their result."""
    started = time.perf_counter()
    try:
        return function(*args, **kwargs)
    finally:
        timings[phase] += time.perf_counter() - started


def _camera_strip(scene: Any, cameras: tuple[str, ...]) -> np.ndarray:
    """Place workspace views in layout order, padding shorter views without resizing."""
    views = [scene.camera_frame(camera) for camera in cameras]
    if len(views) == 1:
        return views[0]
    height = max(view.shape[0] for view in views)
    width = sum(view.shape[1] for view in views)
    frame = np.zeros((height, width, 3), dtype=views[0].dtype)
    left = 0
    for view in views:
        rows, columns = view.shape[:2]
        top = (height - rows) // 2
        frame[top:top + rows, left:left + columns] = view
        left += columns
    return frame


def _regular_bytes(path: Path, limit: int) -> bytes:
    """Reject linked ancestors and special files before opening bounded artifact content."""
    for ancestor in (path, *path.parents):
        if ancestor.is_symlink():
            raise ValueError(f"Submission symlinks are forbidden: {path.name}")
    descriptor = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(descriptor, "rb") as stream:
        metadata = os.fstat(stream.fileno())
        if not stat.S_ISREG(metadata.st_mode) or metadata.st_size > limit:
            raise ValueError(f"Expected a regular file of at most {limit} bytes: {path.name}")
        content = stream.read(limit + 1)
    if len(content) > limit:
        raise ValueError(f"Submission file exceeds {limit} bytes: {path.name}")
    return content


def _timestamp() -> str:
    """Use the experiment's Asia/Shanghai timezone with an explicit UTC offset."""
    return datetime.now(ZoneInfo("Asia/Shanghai")).isoformat()


class Evaluator:
    """Finalize one run after its design sandbox and service endpoints have stopped."""

    def __init__(
        self, config: RunConfig, suite: TaskSuite, *, on_progress: ProgressCallback | None = None,
    ) -> None:
        self.config = config
        self.on_progress = on_progress
        self.suite = suite
        self.result_dir = config.result_dir
        self.design_dir = config.sandbox_dir / "work/design"
        self.private_dir = config.sandbox_dir / "private"
        self.report: dict[str, Any] = {}
        self._episodes: dict[tuple[str, int], dict[str, Any]] = {}

    def finalize(self, session: dict[str, Any], *, interrupted: bool = False) -> dict[str, Any]:
        """Freeze once, evaluate each task/seed, and retain progress on every exit path."""
        if self.report:
            raise RuntimeError("An Evaluator can only finalize one run once")
        self._episodes = {
            (task, seed): self._empty_episode(task, seed, "interrupted" if interrupted else "not_scored")
            for task in self.suite.tasks for seed in self.config.score_seeds
        }
        self.report = self._new_report(session, interrupted)
        scoring_started = None
        try:
            self._write_report()
            if interrupted:
                return self.report
            emit(self.on_progress, "phase", name="Freezing submission")
            try:
                self.report["submission_hashes"] = self._freeze_submission()
            except Exception as exc:
                self.report["status"] = "invalid_submission"
                self.report["submission_error"] = f"{type(exc).__name__}: {exc}"
                self._mark_pending("invalid_submission")
                return self.report
            self.report["status"] = "scoring"
            scoring_started = time.perf_counter()
            emit(self.on_progress, "phase", name="Final scoring")
            self._write_report()
            if self.config.score_workers > 1 and len(self._episodes) > 1:
                self._evaluate_parallel()
            else:
                for task, seed in self._episodes:
                    self._score_started(task, seed)
                    self._evaluate_episode(task, seed)
                    emit(self.on_progress, "score_finished", **self._episodes[task, seed])
                    self._write_report()
            self._verify_submission()
            self._set_final_status(session)
        except KeyboardInterrupt:
            self.report["status"] = "interrupted"
            self._mark_pending("interrupted")
            raise
        except Exception as exc:
            self.report["status"] = "scoring_error"
            self.report["scoring_error"] = f"{type(exc).__name__}: {exc}"
            self._mark_pending("scoring_error")
        finally:
            if scoring_started is not None:
                self.report["scoring_wall_seconds"] = time.perf_counter() - scoring_started
            self._write_report()
        return self.report

    def _score_started(self, task: str, seed: int) -> None:
        """Announce an episode only when a worker actually starts it."""
        if self.on_progress is None:
            print(f"Evaluating {task} seed {seed}", flush=True)
        emit(self.on_progress, "score_started", task=task, seed=seed,
             total=len(self._episodes), steps=0, simulated_seconds=0)

    def _episode_job(
        self, task: str, seed: int, row: dict[str, Any], cancelled: Event, events: SimpleQueue,
    ) -> None:
        """Own environment and renderer lifetimes in one thread; queue host progress events."""
        if cancelled.is_set():
            return
        worker = Evaluator(self.config, self.suite, on_progress=lambda kind, data: events.put((kind, data)))
        worker._episodes[task, seed] = row
        emit(worker.on_progress, "score_started", task=task, seed=seed,
             total=len(self._episodes), steps=0, simulated_seconds=0)
        worker._evaluate_episode(task, seed, cancelled=cancelled)

    def _evaluate_parallel(self) -> None:
        """Publish finished rows on the calling thread and join all workers before any exit."""
        cancelled, events = Event(), SimpleQueue()
        pool = ThreadPoolExecutor(max_workers=min(self.config.score_workers, len(self._episodes)),
                                  thread_name_prefix="coding-score")
        pending = {}

        def publish(key: tuple[str, int], row: dict[str, Any]) -> None:
            """Keep the report's original row reference while merging a stopped worker's results."""
            self._episodes[key].update(row)

        try:
            for (task, seed), episode in self._episodes.items():
                row = dict(episode)
                future = pool.submit(self._episode_job, task, seed, row, cancelled, events)
                pending[future] = ((task, seed), row)
            while pending:
                done, _ = wait(pending, timeout=0.05, return_when=FIRST_COMPLETED)
                while True:
                    try:
                        kind, data = events.get_nowait()
                    except Empty:
                        break
                    if kind == "score_started" and self.on_progress is None:
                        print(f"Evaluating {data['task']} seed {data['seed']}", flush=True)
                    emit(self.on_progress, kind, **data)
                for future in done:
                    key, row = pending[future]
                    future.result()
                    publish(key, row)
                    del pending[future]
                    emit(self.on_progress, "score_finished", **row)
                    self._write_report()
        except BaseException:
            cancelled.set()
            for future in pending:
                future.cancel()
            raise
        finally:
            pool.shutdown(wait=True, cancel_futures=True)
            # Interrupted workers retain measured partial results after closing their resources.
            for key, row in pending.values():
                if "timing_seconds" in row:
                    publish(key, row)

    def _new_report(self, session: dict[str, Any], interrupted: bool) -> dict[str, Any]:
        """Initialize the complete task/seed matrix before validating submitted artifacts."""
        config = self.config
        token_usage = self._token_usage(session)
        return {
            "created": _timestamp(), "status": "interrupted" if interrupted else "freezing",
            "suite": config.suite, "layout": config.layout, "style": config.style,
            "robot_kind": config.robot_kind, "eef_tool": self.suite.eef_tool, "model": config.model,
            "input_type": config.input_type,
            "controller_api": config.controller_api,
            "reasoning_effort": config.reasoning_effort, "trial_seeds": list(config.trial_seeds),
            "trial_count": count_trials(self.private_dir),
            "score_seeds": list(config.score_seeds), "episode_seconds": config.episode_seconds,
            "video_fps": config.video_fps,
            "score_workers": config.score_workers,
            "controller_timeout": config.controller_timeout, "session": session, "submission_hashes": {},
            "token_usage": token_usage,
            "token_cost": estimate_token_cost(token_usage, config.model, config.token_prices),
            "episodes": list(self._episodes.values()),
        }

    def _mark_pending(self, reason: str) -> None:
        for row in self._episodes.values():
            if row["stop_reason"] == "not_scored":
                row["stop_reason"] = reason

    def _set_final_status(self, session: dict[str, Any]) -> None:
        complete = all(
            row["completed"] and row["video_decodes"] is True and not row.get("video_error")
            and not row.get("cleanup_errors") and not row.get("worker_log_failed")
            for row in self._episodes.values()
        )
        self.report["status"] = "completed" if complete else "completed_with_errors"
        if session.get("stop_reason") not in {"completed", "wall_timeout", "manual_candidate"}:
            self.report["status"] = "completed_with_errors"
        if session.get("launcher_error") or session.get("log_capture_failed"):
            self.report["status"] = "completed_with_errors"
            self.report["session_error"] = "Design session setup or log capture failed; inspect private diagnostics"

    def _freeze_submission(self) -> dict[str, str]:
        """Validate the complete candidate, publish read-only copies, and hash each artifact."""
        source, destination, private = self.design_dir, self.result_dir, self.private_dir
        tasks, policy = self.suite.tasks, self.suite.hardware
        for path in (source, source / "controllers", destination):
            if path.is_symlink() or not path.is_dir():
                raise ValueError(f"Expected a submission directory: {path.name}")
        if any(path.name not in {"report.json", "results.log"} for path in destination.iterdir()):
            raise ValueError("The final result directory already contains submission artifacts")
        names = {path.name for path in source.iterdir()
                 if path.name.startswith("robot") and path.suffix.lower() in {".yaml", ".yml"}}
        expected = ({"robot.yaml"} if policy.kind != "modular"
                    else {f"robot_{index}.yaml" for index in range(1, len(names) + 1)})
        if not names or names != expected or len(names) > 8:
            raise ValueError("Expected robot.yaml for Franka or contiguous robot_1.yaml through robot_n.yaml")
        artifacts = {name: _regular_bytes(source / name, 256_000) for name in sorted(names)}
        artifacts["mount.yaml"] = _regular_bytes(source / "mount.yaml", 256_000)
        for task in tasks:
            if Path(task).name != task or task in {".", ".."}:
                raise ValueError("Invalid selected task identifier")
            name = f"controllers/{task}.py"
            artifacts[name] = _regular_bytes(source / name, 1_000_000)
        # Validate off to the side so an invalid submission leaves no partial final candidate.
        with tempfile.TemporaryDirectory(prefix="freeze-", dir=private) as temporary:
            staging = Path(temporary)
            policy.write_candidate(staging, {name: artifacts[name].decode("utf-8") for name in names},
                                   artifacts["mount.yaml"].decode("utf-8"))
            for name, content in artifacts.items():
                path = staging / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(content)
                path.chmod(0o444)
            for path in staging.iterdir():
                path.replace(destination / path.name)
        (destination / "controllers").chmod(0o555)
        return {name: sha256(content).hexdigest() for name, content in sorted(artifacts.items())}

    def _verify_submission(self) -> None:
        """Check that offline execution preserved every frozen artifact."""
        destination, hashes = self.result_dir, self.report["submission_hashes"]
        for name, digest in hashes.items():
            if sha256(_regular_bytes(destination / name, 1_000_000)).hexdigest() != digest:
                raise ValueError(f"Frozen artifact changed: {name}")

    def _empty_episode(self, task: str, seed: int, reason: str) -> dict[str, Any]:
        """Retain a task/seed row even when no environment can be constructed."""
        row = {
            "task": task, "seed": seed, "reward": None, "score": None,
            "outcome_valid": False, "success": None, "failure": None,
            "metrics": None, "effort_efficiency": None, "peak_joint_effort": None,
            "steps": 0, "simulated_seconds": 0.0, "terminated": False, "truncated": False,
            "completed": False, "measurements_partial": False, "stop_reason": reason,
            "video": None, "video_frames": 0, "video_decodes": None,
            "video_fps": self.config.video_fps,
        }
        if self.config.robot_kind not in {"franka", "ur5"}:
            row["module_cost"] = None
        return row

    def _evaluate_episode(self, task: str, seed: int, *, cancelled: Event | None = None) -> dict[str, Any]:
        """Keep measured partial results and close the worker, writer and environment on every exit."""
        config, suite = self.config, self.suite
        row = self._episodes[task, seed]
        started = time.perf_counter()
        timings = row["timing_seconds"] = dict.fromkeys((
            "setup", "controller", "simulation", "video_render", "video_encode",
            "video_validation", "cleanup", "total",
        ), 0.0)
        frame_interval = round(1 / (config.video_fps * CONTROL_TIMESTEP))
        frozen = self.result_dir
        paths = sorted(frozen.glob("robot_*.yaml")) if config.robot_kind == "modular" else [frozen / "robot.yaml"]
        if config.robot_kind != "modular":
            hardware = paths[0]
        else:
            mount = yaml.safe_load((frozen / "mount.yaml").read_text(encoding="utf-8"))
            keys = {instance["robot"] for instance in mount["robots"].values()}
            # Preserve the legacy one-file path shorthand, but keep mapped
            # filename stems (robot_1, ...) available to final workers.
            hardware = paths[0] if keys == {"robot"} and len(paths) == 1 else {
                path.stem: path for path in paths
            }
        private = self.private_dir / "evaluation"
        private.mkdir(mode=0o700, exist_ok=True)
        video = f"demo/{task}_s{seed}.mp4"
        (frozen / "demo").mkdir(exist_ok=True)
        env = controller = writer = None
        frames = steps = 0
        last_recorded_step = -1
        reward = peak_effort = 0.0
        latest_info = None
        terminated = truncated = False
        recording_failed = False

        def record(scene: Any, observation: Any, info: Any, *, final: bool = False) -> None:
            """Recording failure is reported while physical evaluation continues."""
            nonlocal frames, last_recorded_step, latest_info, recording_failed
            latest_info = info
            if writer is None or recording_failed:
                return
            # Sample before rendering: dropping frames after capture saves no GPU work.
            # Keep the terminal state even when it falls between scheduled frames.
            final = final or terminated or truncated or info.get("success", False) or info.get("failure", False)
            if steps % frame_interval and not final:
                return
            try:
                frame = _timed_call(timings, "video_render", _camera_strip, scene, suite.cameras)
                _timed_call(timings, "video_encode", writer.append_data, frame)
                frames += 1
                last_recorded_step = steps
            except Exception as exc:
                row["video_error"] = f"{type(exc).__name__}: {exc}"
                recording_failed = True
                try:
                    _timed_call(timings, "video_encode", writer.close)
                except Exception:
                    pass

        try:
            if cancelled is not None and cancelled.is_set():
                raise KeyboardInterrupt
            env = suite.make_environment(task, hardware, frozen / "mount.yaml", seed, visual=True)
            if cancelled is not None and cancelled.is_set():
                raise KeyboardInterrupt
            if not suite.cameras:
                row["video_error"] = "No authored camera is available"
            else:
                try:
                    writer = imageio.get_writer(frozen / video, fps=config.video_fps, macro_block_size=1)
                except Exception as exc:
                    row["video_error"] = f"{type(exc).__name__}: {exc}"
            original_step = env.step

            def measured_step(action: Any) -> Any:
                """Retain completed transitions even if later physics or recording fails."""
                nonlocal reward, steps, latest_info, peak_effort, terminated, truncated
                if cancelled is not None and cancelled.is_set():
                    raise KeyboardInterrupt
                transition = _timed_call(timings, "simulation", original_step, action)
                reward += float(transition[1])
                steps += 1
                emit(self.on_progress, "score_step", task=task, seed=seed, steps=steps,
                     simulated_seconds=steps * CONTROL_TIMESTEP, reward=reward)
                terminated, truncated, latest_info = transition[2:]
                peak_effort = max(peak_effort, float(np.max(np.abs(transition[0]["joint_effort"]), initial=0)))
                return transition

            env.step = measured_step
            env.reset = partial(_timed_call, timings, "simulation", env.reset)
            context = suite.controller_context(env, seed)
            if cancelled is not None and cancelled.is_set():
                raise KeyboardInterrupt
            options = {} if cancelled is None else {"cancelled": cancelled}
            controller = IsolatedController(context, config.sandbox_dir, frozen, task,
                                            config.controller_timeout, private / f"{task}_s{seed}.stderr", **options)
            worker_control = controller.control

            def control(observation: Any) -> Any:
                """Use the same sensor-only observation boundary as the trial service."""
                if config.input_type == "rgbd":
                    observation = suite.agent_observation(env, observation)
                return _timed_call(timings, "controller", worker_control, observation)

            controller.control = control
            timings["setup"] = time.perf_counter() - started
            result = run_episode(env, controller, seed=seed, on_step=record,
                                 max_episode_time_sec=config.episode_seconds)
            row.update({key: value for key, value in result.items() if key != "final_info"})
            latest_info = result["final_info"]
            row["completed"] = result["stop_reason"] in {
                "success", "reset_success", "failure", "terminated", "truncated",
            }
            row["measurements_partial"] = not row["completed"]
            # A controller error can stop between recording ticks without a terminal transition.
            if last_recorded_step != steps:
                record(env, None, latest_info, final=True)
        except KeyboardInterrupt:
            row["stop_reason"] = "interrupted"
            row["measurements_partial"] = latest_info is not None
            raise
        except Exception as exc:
            row["stop_reason"] = "setup_error" if latest_info is None else "environment_error"
            row["error"] = f"{type(exc).__name__}: {exc}"
            row["measurements_partial"] = latest_info is not None
            with (private / f"{task}_s{seed}.error.log").open("a", encoding="utf-8") as log:
                traceback.print_exc(file=log)
        finally:
            if not timings["setup"]:
                timings["setup"] = time.perf_counter() - started
            if latest_info is not None:
                row.update(reward=reward, steps=steps, simulated_seconds=steps * CONTROL_TIMESTEP,
                           peak_joint_effort=peak_effort, success=bool(latest_info.get("success", False)),
                           failure=bool(latest_info.get("failure", False)))
                if not row["completed"]:
                    row.update(terminated=bool(terminated), truncated=bool(truncated))
                row["metrics"] = suite.metrics(latest_info)
                row["effort_efficiency"] = json_measurements(latest_info.get("effort_efficiency"))
                if config.robot_kind not in {"franka", "ur5"}:
                    row["module_cost"] = json_measurements(latest_info.get("module_cost"))
            if row["stop_reason"] == "controller_error":
                row.update(score=0.0, outcome_valid=True, success=False, failure=True)
            elif row["completed"]:
                row["outcome_valid"] = True
                row["score"] = 1.0 if row["success"] else 0.0
            for resource in (controller, writer, env):
                if resource is not None:
                    try:
                        phase = "video_encode" if resource is writer else "cleanup"
                        _timed_call(timings, phase, resource.close)
                    except Exception as exc:
                        row.setdefault("cleanup_errors", []).append(f"{type(exc).__name__}: {exc}")
            if controller is not None:
                row["controller_stderr"] = os.path.relpath(private / f"{task}_s{seed}.stderr", frozen)
                row["worker_stderr_truncated"] = controller.log_truncated
                row["worker_log_failed"] = controller.log_failed
            row["video_frames"] = frames
            if frames:
                row["video"] = video
                validation_started = time.perf_counter()
                try:
                    with imageio.get_reader(frozen / video) as reader:
                        first, last = reader.get_data(0), reader.get_data(frames - 1)
                        if first.shape != last.shape or first.ndim != 3 or first.shape[2] != 3:
                            raise ValueError("Recorded frames do not decode as matching RGB images")
                    row["video_decodes"] = True
                except Exception as exc:
                    row["video_decodes"] = False
                    row["video_error"] = f"{type(exc).__name__}: {exc}"
                finally:
                    timings["video_validation"] = time.perf_counter() - validation_started
            elif "video_error" not in row:
                row["video_error"] = "No rollout frames were recorded"
            timings["total"] = time.perf_counter() - started
        return row

    def _token_usage(self, session: dict[str, Any]) -> dict[str, Any]:
        """Sum completed turns only; never present partial capture as a full session total."""
        path = self.private_dir / "codex.jsonl"
        counts = {name: [] for name in (
            "input_tokens", "cached_input_tokens", "output_tokens", "reasoning_output_tokens",
        )}
        threads: list[str] = []
        turns = 0
        damaged = False
        if path.exists():
            with path.open(encoding="utf-8") as stream:
                for line in stream:
                    try:
                        event = json.loads(line)
                    except (ValueError, RecursionError):
                        damaged = True
                        continue
                    if not isinstance(event, dict):
                        damaged = True
                        continue
                    if event.get("type") == "capture.notice":
                        damaged = True
                    if event.get("type") == "thread.started" and isinstance(event.get("thread_id"), str):
                        threads.append(event["thread_id"])
                    if event.get("type") == "turn.completed":
                        turns += 1
                        usage = event.get("usage")
                        for name, values in counts.items():
                            value = usage.get(name) if isinstance(usage, dict) else None
                            values.append(value if type(value) is int and value >= 0 else None)
        complete = (session.get("exit_code") == 0 and session.get("stop_reason") == "completed" and turns > 0
                    and not damaged and not session.get("events_truncated") and not session.get("log_capture_failed"))
        observed = {name: sum(values) if values and all(value is not None for value in values) else None
                    for name, values in counts.items()}
        totals = {name: value if complete else None for name, value in observed.items()}
        totals["total_tokens"] = (totals["input_tokens"] + totals["output_tokens"]
                                  if totals["input_tokens"] is not None and totals["output_tokens"] is not None else None)
        return {
            "source": "sandbox/private/codex.jsonl", "scope": "one Codex design invocation; excludes offline scoring",
            "session_ids": list(dict.fromkeys(threads)), "completed_turns": turns, "coverage_complete": complete,
            **totals, "observed_completed_turns": observed,
            "unavailable_fields": [name for name, value in totals.items() if value is None],
            "note": (("Missing fields were not emitted by Codex." if any(value is None for value in totals.values())
                      else "All listed totals were emitted by Codex.") if complete
                     else "Full-session totals unavailable: invocation or event capture is incomplete."),
        }

    def _write_report(self) -> None:
        """Atomically refresh the report and a readable row for every selected task/seed."""
        directory, report = self.result_dir, self.report
        report["updated"] = _timestamp()
        safe = json_measurements(report)
        pending = directory / ".report.json.tmp"
        pending.write_text(json.dumps(safe, allow_nan=False, indent=2) + "\n", encoding="utf-8")
        pending.replace(directory / "report.json")
        lines = [f"Status: {report['status']}",
                 f"Suite: {report['suite']}  layout: {report['layout']}  style: {report['style']}",
                 f"Hardware: {report['robot_kind']}  model: {report['model']}",
                 f"Trial resets: {report['trial_count']}",
                 "Unavailable measurements are null. Task failure does not imply an execution error.", ""]
        for row in safe["episodes"]:
            lines.append(json.dumps(row, allow_nan=False, sort_keys=True))
        lines += ["", "Token usage: " + json.dumps(safe["token_usage"], allow_nan=False, sort_keys=True)]
        lines += ["Token cost: " + json.dumps(safe["token_cost"], allow_nan=False, sort_keys=True)]
        for name in ("submission_error", "scoring_error", "session_error"):
            if name in report:
                lines.append(f"{name}: {report[name]}")
        pending = directory / ".results.log.tmp"
        pending.write_text("\n".join(lines) + "\n", encoding="utf-8")
        pending.replace(directory / "results.log")
