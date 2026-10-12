"""Command-line public evaluation API."""

from __future__ import annotations

import argparse
import json

from .runner import evaluate
from .catalog import list_task_suites, resolve_suite


def main():
    """Evaluate a suite and print its report path; task failure is a valid result."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list-suites", action="store_true")
    parser.add_argument("--describe-suite", action="store_true")
    parser.add_argument("--suite", help="Suite name from byorobotsim's TASK_REGISTRY")
    parser.add_argument("--candidate", help="Candidate directory")
    parser.add_argument("--mode", choices=("task-level", "workspace-level"))
    parser.add_argument("--layout", default="layout01")
    parser.add_argument("--style", default="style01")
    parser.add_argument("--seeds", nargs="+", type=int, default=[0])
    parser.add_argument("--workers", type=int, default=10, help="Concurrent task evaluations (default: 10; seeds run sequentially per task)")
    parser.add_argument("--max-steps", type=int, default=600)
    parser.add_argument("--episode-timeout-sec", type=float, default=300.0)
    parser.add_argument("--control-timestep", type=float, default=0.05)
    parser.add_argument("--physics-timestep", type=float, default=0.00005)
    parser.add_argument("--simulation-device", default="cpu", help="Physics device: cpu or cuda:N (MuJoCo Warp)")
    parser.add_argument("--no-privileged-obs", action="store_true")
    args = parser.parse_args()
    if args.list_suites:
        print(json.dumps(list_task_suites(), indent=4))
        return
    if not args.suite:
        parser.error("--suite is required for description or evaluation")
    settings = {key: getattr(args, key) for key in ("layout", "style", "seeds", "max_steps", "episode_timeout_sec", "control_timestep", "physics_timestep")}
    settings["simulation_device"] = args.simulation_device
    settings["allow_privileged_obs"] = not args.no_privileged_obs
    if args.describe_suite:
        print(json.dumps(resolve_suite(args.suite, **settings), indent=4))
        return
    if not args.candidate:
        parser.error("--candidate is required for evaluation")
    path = evaluate(args.suite, args.candidate, args.mode, workers=args.workers, **settings)
    print(path)
    report = json.loads(path.read_text())
    raise SystemExit(0 if report["status"] == "completed" else 2)


if __name__ == "__main__":
    main()
