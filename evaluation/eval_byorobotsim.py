"""Evaluate native Franka/Piper arms across workstation and pantry layouts."""

from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

from dotenv import load_dotenv
import yaml

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.configs.loader import ROOT, load_config
from evaluation.runner import build_parser as runner_parser


WORKSPACES = {"workstation_desk": "workstation_assistant", "pantry": "pantry_assistant"}


def build_parser():
    """Extend the episode runner with selectors for the native-arm suite."""
    parser = runner_parser()
    parser.description = __doc__
    parser.set_defaults(max_consecutive_motion_failures=5)
    action = next(action for action in parser._actions if action.dest == "eval_config")
    action.required = False
    action.help = "Optional base environment YAML; robot, mount, suite, task and layout are replaced"
    parser.add_argument("--workspaces", nargs="+", choices=tuple(WORKSPACES), default=list(WORKSPACES))
    parser.add_argument("--robots", nargs="+", choices=("franka", "piper"), default=["franka", "piper"])
    parser.add_argument("--layouts", nargs="+", choices=("layout01", "layout02", "layout03", "layout04"),
                        default=[f"layout{i:02}" for i in range(1, 5)])
    parser.add_argument("--styles", nargs="+", choices=("style01", "style02", "style03", "style04"),
                        help="Styles to evaluate; default is the base YAML style, or style01")
    parser.add_argument("--tasks", nargs="+", help="Task IDs from the selected suites; default is every task")
    parser.add_argument("--seeds", nargs="+", type=int, help="Seeds; default is the base YAML seed, or 0")
    parser.add_argument("--num-workers", type=int, default=1, help="Concurrent episodes (default: 1)")
    parser.add_argument("--dry-run", action="store_true", help="Write resolved episode configs without running them")
    return parser


def jobs_for(args):
    """Resolve layout-specific hardware and enumerate tasks without starting a simulator."""
    from byorobotsim.envs.task.registry import TASK_REGISTRY

    base = load_config(args.eval_config) if args.eval_config else {}
    if base and base["benchmark"] != "byorobotsim":
        raise ValueError("Base config must use benchmark: byorobotsim")
    available = {workspace: [cls.TASK_ID for cls in TASK_REGISTRY[suite]]
                 for workspace, suite in WORKSPACES.items() if workspace in args.workspaces}
    unknown = set(args.tasks or ()) - {task for tasks in available.values() for task in tasks}
    if unknown:
        raise ValueError(f"Unknown tasks in selected workspaces: {sorted(unknown)}")
    seeds = list(dict.fromkeys(args.seeds if args.seeds is not None else [base.get("seed", 0)]))
    if any(type(seed) is not int or seed < 0 for seed in seeds):
        raise ValueError("Seeds must be nonnegative integers")
    jobs = []
    for workspace, tasks in available.items():
        for robot in dict.fromkeys(args.robots):
            for layout in dict.fromkeys(args.layouts):
                template = ROOT / f"evaluation/configs/byorobotsim/{workspace}/L{layout[-2:]}_{robot}.yaml"
                template_config = load_config(template)
                config = dict(template_config, **base)
                if args.image_size is not None:
                    config["image_size"] = args.image_size
                config.setdefault("image_size", 512)
                if type(config["image_size"]) is not int or config["image_size"] < 1:
                    raise ValueError("image_size must be a positive integer")
                # Hardware and workspace selection must always agree.
                config.update({key: value for key, value in template_config.items()
                               if key in {"benchmark", "task_suite", "robot", "mount", "layout"}})
                for style in dict.fromkeys(args.styles or [config["style"]]):
                    for task in tasks:
                        if args.tasks and task not in args.tasks:
                            continue
                        for seed in seeds:
                            label = f"{workspace}/{robot}/{layout}/{style}/{task}/seed_{seed}"
                            jobs.append((label, dict(config, task=task, style=style, seed=seed)))
    return jobs


def runtime_flags(args):
    """Forward controller and worker flags using the shared episode parser."""
    flags = []
    for action in runner_parser()._actions:
        if action.dest in {"help", "eval_config", "log_dir", "port"}:
            continue
        value = getattr(args, action.dest)
        if value is None:
            continue
        if action.nargs == 0:
            if value:
                flags.append(action.option_strings[0])
        else:
            flags.extend((action.option_strings[0], str(value)))
    return flags


def evaluate_job(label, config_path, flags, port):
    """Run an isolated episode and retain errors alongside unsuccessful outcomes."""
    directory = config_path.parent
    result = {"episode": label, "config": str(config_path), "success": False}
    try:
        with (directory / "output.log").open("w") as output:
            process = subprocess.run(
                [sys.executable, "-m", "evaluation", "--eval-config", str(config_path), *flags,
                 "--log-dir", str(directory / "runs"), "--port", str(port)],
                cwd=ROOT, stdout=output, stderr=subprocess.STDOUT, check=False,
            )
        result["returncode"] = process.returncode
        reports = list((directory / "runs").rglob("report.json"))
        if process.returncode != 0:
            result["error"] = f"Runner exited with code {process.returncode}; see {directory / 'output.log'}"
        elif len(reports) != 1:
            result["error"] = f"Expected one report, found {len(reports)}"
        else:
            report = json.loads(reports[0].read_text())
            if type(report.get("success")) is not bool:
                raise ValueError("Episode report has no boolean success field")
            result.update(success=report["success"], report=str(reports[0]))
            if report.get("error"):
                result["error"] = report["error"]
    except (OSError, ValueError) as exc:
        result["error"] = str(exc)
    return result


def main(argv=None):
    """Write reproducible episode configs and execute the selected benchmark grid."""
    load_dotenv(ROOT / ".env", override=False)
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.num_workers < 1:
        parser.error("--num-workers must be positive")
    if not args.dry_run and not args.model:
        parser.error("Provide --model or OPENAI_MODEL")
    try:
        jobs = jobs_for(args)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if not args.no_viewer and not 1 <= args.port <= 65536 - len(jobs):
        parser.error(f"--port must leave room for {len(jobs)} viewer ports")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    directory = args.log_dir.expanduser().absolute() / "byorobotsim-batch" / f"{stamp}-{uuid4()}"
    entries = []
    for label, config in jobs:
        path = directory / label / "eval_config.yaml"
        path.parent.mkdir(parents=True)
        path.write_text(yaml.safe_dump(config, sort_keys=False, indent=4))
        entries.append((label, path))
    (directory / "manifest.json").write_text(json.dumps([{"episode": label, "config": str(path)}
                                                        for label, path in entries], indent=4) + "\n")
    print(f"Episodes: {len(entries)}\nBatch logs: {directory}", flush=True)
    if args.dry_run:
        return 0
    flags = runtime_flags(args)
    results = []
    with ThreadPoolExecutor(max_workers=args.num_workers) as executor:
        futures = [executor.submit(evaluate_job, label, path, flags, args.port + index)
                   for index, (label, path) in enumerate(entries)]
        for future in as_completed(futures):
            result = future.result()
            results.append(result)
            (directory / "results.json").write_text(json.dumps(results, indent=4) + "\n")
            status = "ERROR" if "error" in result else "SUCCESS" if result["success"] else "FAIL"
            print(f"[{len(results)}/{len(entries)}] {status}: {result['episode']}", flush=True)
    print(f"Success: {sum(item['success'] for item in results)}/{len(results)}; "
          f"execution errors: {sum('error' in item for item in results)}", flush=True)
    return 1 if any("error" in item for item in results) else 0


if __name__ == "__main__":
    sys.exit(main())
