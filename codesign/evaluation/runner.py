"""Resolve both candidate layouts and aggregate isolated episode workers."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import jsonschema
import yaml

from .catalog import module_catalog, resolve_suite, simulator_provenance
from .worker import write_json


ROOT = Path(__file__).resolve().parents[2]
PUBLIC = ROOT / "codesign" / "baseline" / ".agents"


def document(path, schema):
    """Load a YAML document and validate it against a public schema."""
    value = yaml.safe_load(Path(path).read_text())
    jsonschema.Draft202012Validator(json.loads((PUBLIC / "schemas" / schema).read_text())).validate(value)
    return value


def candidate_mode(candidate, suite, mode=None):
    """Use explicit metadata or infer an unambiguous complete hardware layout."""
    manifest = candidate / "candidate.yaml"
    if manifest.exists():
        metadata = document(manifest, "candidate.schema.json")
        if metadata["suite"] != suite["id"]:
            raise ValueError("Candidate belongs to a different suite")
        if mode is not None and mode != metadata["mode"]:
            raise ValueError("Requested mode contradicts candidate.yaml")
        return metadata["mode"]
    if mode is not None:
        if mode not in {"task-level", "workspace-level"}:
            raise ValueError("Unknown design mode")
        return mode
    task_hardware = any((candidate / "tasks" / task["id"] / name).exists() for task in suite["tasks"] for name in ("robot.yaml", "mount.yaml"))
    shared_hardware = any((candidate / name).exists() for name in ("robot.yaml", "mount.yaml")) or (candidate / "workspaces").exists()
    if task_hardware == shared_hardware:
        raise ValueError("Missing or ambiguous hardware layout; provide candidate.yaml or --mode")
    return "task-level" if task_hardware else "workspace-level"


def candidate_files(candidate, suite, task, mode):
    """Resolve exactly the allowed hardware location, rejecting mixed layouts."""
    if mode == "task-level":
        if any((candidate / name).exists() for name in ("robot.yaml", "mount.yaml", "workspaces")):
            raise ValueError("Task-level candidates cannot contain shared hardware")
        hardware = candidate / "tasks" / task["id"]
    else:
        if any((candidate / "tasks" / item["id"] / name).exists() for item in suite["tasks"] for name in ("robot.yaml", "mount.yaml")):
            raise ValueError("Workspace-level candidates cannot override hardware per task")
        hardware = candidate if len(suite["workspaces"]) == 1 else candidate / "workspaces" / task["workspace"]
        if len(suite["workspaces"]) == 1 and (candidate / "workspaces").exists():
            raise ValueError("Single-workspace suites use hardware at candidate root")
        if len(suite["workspaces"]) > 1 and any((candidate / name).exists() for name in ("robot.yaml", "mount.yaml")):
            raise ValueError("Multi-workspace suites use workspaces/<workspace_id>/ hardware")
    files = {"robot": hardware / "robot.yaml", "mount": hardware / "mount.yaml", "controller": candidate / "tasks" / task["id"] / "controller.py"}
    for path in files.values():
        if not path.is_file():
            raise FileNotFoundError(f"Missing candidate artifact: {path.relative_to(candidate)}")
        if not path.resolve().is_relative_to(candidate):
            raise ValueError("Candidate artifacts cannot link outside the candidate directory")
    return files


def run_worker(request, output, timeout):
    """Bound a worker's wall time and retain diagnostics after hangs or native crashes."""
    output.mkdir(parents=True)
    write_json(output / "request.json", request)
    write_json(output / "episode.json", {"status": "running", "stage": "worker_start", "success": False, "errors": []})
    started = time.monotonic()
    with (output / "worker.log").open("w") as log:
        process = subprocess.Popen(
            [sys.executable, "-m", "codesign.evaluation.worker", str(output / "request.json"), str(output)],
            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        timed_out = False
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
    report = json.loads((output / "episode.json").read_text())
    if timed_out or process.returncode != 0 or report["status"] == "running":
        report.update(status="error", success=False, effort_efficiency=None)
        report.setdefault("errors", []).append({
            "stage": report.get("stage", "worker_start"),
            "type": "Timeout" if timed_out else "WorkerCrash",
            "message": f"Episode exceeded {timeout}s" if timed_out else f"Worker exited with code {process.returncode}; see worker.log",
        })
    report.update(seed=request["seed"], task_id=request["task"]["id"], wall_time_sec=time.monotonic() - started)
    write_json(output / "episode.json", report)
    return report


def evaluate(suite, candidate, mode=None, *, workers=10, **settings):
    """Evaluate a complete suite, replacing the candidate's previous eval directory."""
    if type(workers) is not int or workers < 1:
        raise ValueError("workers must be a positive integer")
    started = time.monotonic()
    candidate = Path(candidate).resolve()
    if not candidate.is_dir():
        raise ValueError("Candidate directory must exist")
    run = candidate / "eval"
    if run.is_symlink():
        raise ValueError("eval cannot be a symlink")
    if run.exists():
        shutil.rmtree(run)
    run.mkdir()
    summary = {"schema_version": "1.0", "status": "error", "candidate": str(candidate), "workers": workers, "tasks": [], "errors": []}
    try:
        suite = resolve_suite(suite, **settings)
        mode = candidate_mode(candidate, suite, mode)
        summary.update(suite=suite["id"], mode=mode, suite_config=suite, module_catalog=module_catalog(),
                       simulator=simulator_provenance())
        summary["artifact_hashes"] = {}
        # Resolve and hash source artifacts; candidates must remain unchanged during evaluation.
        task_files, failures = {}, {}
        for task in suite["tasks"]:
            try:
                files = candidate_files(candidate, suite, task, mode)
                task_files[task["id"]] = {key: str(path) for key, path in files.items()}
                for key, path in files.items():
                    data = path.read_bytes()
                    summary["artifact_hashes"][str(path.relative_to(candidate))] = hashlib.sha256(data).hexdigest()
            except Exception as exc:
                failures[task["id"]] = {"stage": "candidate_layout", "type": type(exc).__name__, "message": str(exc)}
        def evaluate_task(task):
            episodes = []
            (run / task["id"]).mkdir(parents=True, exist_ok=True)
            for seed in suite["seeds"]:
                output = run / task["id"] / f"seed_{seed}"
                if task["id"] in failures:
                    output.mkdir(parents=True)
                    episode = {"task_id": task["id"], "seed": seed, "status": "error", "success": False,
                               "stage": "candidate_layout", "errors": [failures[task["id"]]]}
                    write_json(output / "episode.json", episode)
                else:
                    episode = run_worker({"suite": suite, "task": task, "seed": seed,
                                          "files": task_files[task["id"]]},
                                         output, suite["episode_timeout_sec"])
                episodes.append(episode)
            success_rate = sum(item["status"] == "completed" and item["success"] for item in episodes) / len(episodes)
            costs = [item["module_cost"] for item in episodes if item.get("module_cost") is not None]
            efforts = [item["effort_efficiency"] for item in episodes if item["status"] == "completed" and item.get("effort_efficiency") is not None]
            task_report = {"id": task["id"], "workspace": task["workspace"], "success_rate": success_rate,
                           "module_cost": costs[0] if costs else None,
                           "effort_efficiency": sum(efforts) / len(efforts) if len(efforts) == len(episodes) else None,
                           "episodes": episodes}
            write_json(run / task["id"] / "summary.json", task_report)
            return task_report

        # Threads supervise isolated subprocesses; simulator state is never shared.
        completed = {}
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = [pool.submit(evaluate_task, task) for task in suite["tasks"]]
            for future in as_completed(futures):
                task_report = future.result()
                completed[task_report["id"]] = task_report
                summary["tasks"] = [completed[task["id"]] for task in suite["tasks"]
                                    if task["id"] in completed]
                write_json(run / "summary.json", summary)
        tasks = summary["tasks"]
        costs = [task["module_cost"] for task in tasks]
        unique_costs = {}
        for task in tasks:
            key = task["id"] if mode == "task-level" else task["workspace"]
            unique_costs[key] = task["module_cost"]
        summary["metrics"] = {
            "success_rate": sum(task["success_rate"] for task in tasks) / len(tasks),
            "module_cost": None if any(cost is None for cost in costs) else sum(costs) / len(costs),
            "total_design_module_cost": None if any(cost is None for cost in unique_costs.values()) else sum(unique_costs.values()),
            "effort_efficiency": None if any(task["effort_efficiency"] is None for task in tasks) else sum(task["effort_efficiency"] for task in tasks) / len(tasks),
            "episode_count": sum(len(task["episodes"]) for task in tasks),
            "error_count": sum(item["status"] == "error" for task in tasks for item in task["episodes"]),
        }
        summary["status"] = "completed_with_errors" if summary["metrics"]["error_count"] else "completed"
    except Exception as exc:
        summary["errors"].append({"stage": "suite_config", "type": type(exc).__name__, "message": str(exc)})
    summary["wall_time_sec"] = time.monotonic() - started
    write_json(run / "summary.json", summary)
    lines = [f"# Evaluation: {summary.get('suite', 'invalid configuration')}", "", f"Status: {summary['status']}", "",
             "```json", json.dumps(summary.get("metrics", {}), indent=4), "```", ""]
    for error in summary["errors"]:
        lines.append(f"- {error['stage']}: {error['type']}: {error['message']}")
    for task in summary["tasks"]:
        lines.extend([f"## {task['id']}", "", f"Success rate: {task['success_rate']:.3f}; module cost: {task['module_cost']}; effort efficiency: {task['effort_efficiency']}", ""])
        for episode in task["episodes"]:
            lines.append(f"- Seed {episode['seed']}: {episode['status']}, success={episode['success']}, steps={episode.get('steps', 0)}, stop={episode.get('stop_reason', episode.get('stage'))}")
            for error in episode.get("errors", []):
                lines.append(f"    - {error['stage']}: {error['type']}: {error['message']}")
        lines.append("")
    (run / "feedback.md").write_text("\n".join(lines) + "\n")
    return run / "summary.json"
