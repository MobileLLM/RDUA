"""Run one or all authored controllers through the common evaluation loop."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from typing import Any

import numpy as np

from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

from .catalogue import controller_catalogue, load_controller
from .runner import MAX_EPISODE_TIME_SEC, run_episode


def json_value(value: Any) -> Any:
    """Convert numerical results and configuration paths to JSON-compatible values."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"Cannot serialize {type(value).__name__}")


def main() -> None:
    """Select task controllers, evaluate complete episodes, and save measured results."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", help="logical suite, for example door or laboratory")
    parser.add_argument("--task", help="task ID; omit to evaluate every controller in the selected suite")
    parser.add_argument("--list", action="store_true", help="list available task/controller pairs")
    parser.add_argument("--seed", type=int, nargs="+", default=[0])
    parser.add_argument("--layout", default="layout01")
    parser.add_argument("--style", default="style01")
    parser.add_argument("--design", default="001", help="numbered robot design ID")
    parser.add_argument("--engine", choices=("mujoco", "sapien"), default="mujoco")
    parser.add_argument("--robot", type=Path)
    parser.add_argument("--mount", type=Path)
    parser.add_argument("--controller", help="override controller using module:Class or path.py:Class")
    parser.add_argument(
        "--config", type=Path, help="JSON with env_config, sim_config, and gym_config overrides"
    )
    parser.add_argument("--max-steps", type=int)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    config = {} if args.config is None else json.loads(args.config.read_text())
    selected = [
        entry
        for entry in controller_catalogue(
            suites=None if args.suite is None else (args.suite,),
            workspace_layout=config.get("env_config", {}).get("workspace_layout", args.layout),
            workspace_style=config.get("env_config", {}).get("workspace_style", args.style),
            design_id=args.design,
        )
        if (args.suite is None or entry["suite"] == args.suite)
        and (args.task is None or entry["task"] == args.task)
    ]
    if not selected:
        parser.error("No authored controllers match the requested suite/task, layout/style, and design")
    if args.list:
        keys = ("suite", "task", "workspace_layout", "workspace_style", "design_id")
        print(json.dumps([{key: entry[key] for key in keys} for entry in selected], indent=2))
        return
    reports = []
    for entry in selected:
        controller = entry["controller"] if args.controller is None else load_controller(args.controller)
        robot = args.robot or entry["robot"]
        mount = args.mount or entry["mount"]
        env_config = {
            "workspace_layout": args.layout,
            "workspace_style": args.style,
            "engine": args.engine,
            **config.get("env_config", {}),
        }
        sim_config = SimulationConfig(**{
            "headless": not args.viewer, "graphics": args.viewer, **config.get("sim_config", {}),
        })
        gym_options = {
            "control_timestep": 0.02,
            "max_episode_time_sec": entry["episode_seconds"],
            "allow_privileged_obs": controller.requires_privileged_obs,
            **config.get("gym_config", {}),
        }
        seconds = gym_options["max_episode_time_sec"]
        gym_options["max_episode_time_sec"] = (
            MAX_EPISODE_TIME_SEC if seconds is None else min(seconds, MAX_EPISODE_TIME_SEC)
        )
        gym_config = RobotGymnasiumConfig(**gym_options)
        with entry["env"](
            robot_path=robot, mount_path=mount, sim_config=sim_config, gym_config=gym_config, **env_config
        ) as env:
            episodes = [
                run_episode(env, controller.from_environment(env), seed=seed, max_steps=args.max_steps)
                for seed in args.seed
            ]
            report = {
                "configuration": {
                    "environment": f"{entry['env'].__module__}.{entry['env'].__name__}",
                    "robot": str(robot),
                    "mount": str(mount),
                    "env_config": env_config,
                    "sim_config": asdict(env.runtime.config),
                    "gym_config": asdict(env.gym_config),
                },
                "episodes": episodes,
                "success_rate": sum(episode["success"] for episode in episodes) / len(episodes),
            }
        reports.append(report)
        for episode in report["episodes"]:
            print(json.dumps({"suite": entry["suite"], **episode}, default=json_value), flush=True)
        if args.output is not None:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(reports, indent=2, default=json_value) + "\n")
    if any(not episode["success"] for report in reports for episode in report["episodes"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
