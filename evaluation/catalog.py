"""Read public simulator contracts without duplicating their definitions."""

from __future__ import annotations

from dataclasses import asdict
from importlib.metadata import distribution
import json
import math
from pathlib import Path
import re

import byorobotsim
import yaml

from byorobotsim.envs.task.registry import TASK_REGISTRY, list_task_suites
from byorobotsim.sim.core.joint_profiles import load_joint_profiles
from byorobotsim.sim.core.robot import EMBODIMENT_ROOT, GripperProfile


PACKAGE = Path(byorobotsim.__file__).resolve().parent


def simulator_provenance():
    """Identify the installed distribution and its pinned VCS revision when present."""
    package = distribution("byorobotsim")
    direct_url = package.read_text("direct_url.json")
    return {"version": package.version, "direct_url": json.loads(direct_url) if direct_url else None}


def module_catalog():
    """Read available module kinds, joint profiles, gripper manifests, and costs."""
    schema = yaml.safe_load((PACKAGE / "schemas" / "robot.embodiment.schema.yaml").read_text())
    kinds = [entry["properties"]["type"]["const"] for entry in schema["$defs"].values()
             if isinstance(entry, dict) and "type" in entry.get("properties", {})]
    grippers = {}
    for source in sorted(EMBODIMENT_ROOT.glob("*/manifest.json")):
        data = json.loads(source.read_text())
        if "profile_id" in data:
            profile = GripperProfile.from_manifest(data["profile_id"])
            grippers[profile.profile_id] = data
    return {
        "module_types": kinds,
        "joint_profiles": {key: asdict(value) for key, value in load_joint_profiles().items()},
        "gripper_profiles": grippers,
        "module_cost": json.loads((PACKAGE / "sim" / "gym" / "module_cost.json").read_text()),
        "quantity_limits": None,
        "source": "byorobotsim (installed package)",
    }


def validate_modules(robot_document):
    """Reject unavailable profiles, including unsupported placeholder grippers."""
    catalog = module_catalog()
    counts = {}
    for module in robot_document["modules"]:
        kind = module["type"]
        if kind not in catalog["module_types"]:
            raise ValueError(f"Unavailable module type: {kind}")
        if kind in {"joint", "gripper"} and module["profile"] not in catalog[kind + "_profiles"]:
            raise ValueError(f"Unavailable {kind} profile: {module['profile']}")
        key = kind if kind == "arm" else f"{kind}:{module['profile']}"
        counts[key] = counts.get(key, 0) + 1
    return counts


def task_manifest(task_id):
    """Locate the installed declarative task description, never evaluator source."""
    matches = list((PACKAGE / "envs" / "task").rglob(task_id + ".yaml"))
    if len(matches) != 1:
        raise ValueError(f"Expected one public manifest for {task_id}, found {len(matches)}")
    return matches[0]


def workspace_source_id(workspace_type, kind, requested):
    """Resolve an upstream document ID or unambiguous filename stem."""
    sources = []
    for source in (PACKAGE / "envs" / "workspace").glob(f"*/{kind}/*.yaml"):
        data = yaml.safe_load(source.read_text())
        if data.get("workspace_type") == workspace_type:
            sources.append((source.stem, data["id"]))
    exact = [identifier for _, identifier in sources if identifier == requested]
    matches = exact or [identifier for stem, identifier in sources if stem == requested]
    if len(matches) != 1:
        raise ValueError(f"Unknown or ambiguous {kind} selection {requested!r} for {workspace_type}; available: {[identifier for _, identifier in sources]}")
    return matches[0]


def resolve_suite(name, *, layout="layout01", style="style01", seeds=(0, 1, 2), max_steps=600,
                  episode_timeout_sec=180.0, control_timestep=0.05, physics_timestep=0.00005,
                  allow_privileged_obs=True):
    """Use the simulator registry directly; attach harness execution settings only."""
    if name not in TASK_REGISTRY:
        raise ValueError(f"Unknown suite {name!r}; choose from {list_task_suites()}")
    if not seeds or len(seeds) != len(set(seeds)) or any(type(seed) is not int or seed < 0 for seed in seeds):
        raise ValueError("Seeds must be distinct nonnegative integers")
    if type(max_steps) is not int or max_steps < 1:
        raise ValueError("max_steps must be a positive integer")
    for value in (episode_timeout_sec, control_timestep, physics_timestep):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Timing settings must be finite and positive")
    ratio = control_timestep / physics_timestep
    if ratio < 1 or abs(ratio - round(ratio)) > 1e-7:
        raise ValueError("Control timestep must be an integer multiple of physics timestep")
    tasks, workspaces = [], {}
    for cls in TASK_REGISTRY[name]:
        task_id = cls.TASK_ID
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", task_id):
            raise ValueError("Unsafe task ID in upstream registry")
        declaration = yaml.safe_load(task_manifest(task_id).read_text())
        workspace_type = declaration["workspace_type"]
        tasks.append({"id": task_id, "task_id": task_id, "workspace": workspace_type})
        if workspace_type not in workspaces:
            workspaces[workspace_type] = {
                "type": workspace_type,
                "layout": workspace_source_id(workspace_type, "layouts", layout),
                "style": workspace_source_id(workspace_type, "styles", style),
            }
    if not tasks:
        raise ValueError("Registered suite is empty")
    return {
        "id": name, "tasks": tasks, "workspaces": workspaces, "seeds": list(seeds),
        "max_steps": max_steps, "episode_timeout_sec": episode_timeout_sec,
        "control_timestep": control_timestep, "physics_timestep": physics_timestep,
        "allow_privileged_obs": allow_privileged_obs,
    }

