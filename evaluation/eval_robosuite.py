"""Evaluate the robosuite single-arm suite for a selected robot and random seeds."""

from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

import yaml
from dotenv import load_dotenv
from tqdm import tqdm

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from evaluation.configs.loader import ROOT, load_config
from evaluation.workers.robosuite import SUITE_TASKS, robot_name, task_name
from evaluation.runner import build_parser as runner_parser


def build_parser():
    parser = runner_parser()
    parser.description = __doc__
    action = next(action for action in parser._actions if action.dest == "eval_config")
    action.required = False
    action.default = ROOT / "evaluation/configs/robosuite/lift.yaml"
    action.help = "Base environment YAML; task and optionally robot/seed are replaced for the sweep"
    parser.add_argument("--robot", type=robot_name,
                        help="Robot override: panda, ur5 (UR5e), or iiwa; defaults to the YAML robot")
    parser.add_argument("--tasks", nargs="+", type=task_name, default=list(SUITE_TASKS),
                        help="Task names; defaults to Lift Stack NutAssembly PickPlace Door")
    parser.add_argument("--seeds", nargs="+", type=int, help="Seeds to evaluate per task; defaults to the YAML seed")
    parser.add_argument("--num-workers", "--num_workers", type=int, default=4,
                        help="Number of concurrent evaluations (default: 4)")
    return parser


def runner_arguments(args):
    """Forward runtime flags using the shared runner's argument definitions."""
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


def evaluate_job(config, flags, directory, task, seed, port):
    robot = config["robot"]
    job_dir = directory / robot / task / f"seed_{seed}"
    job_dir.mkdir(parents=True)
    config_path = job_dir / "eval_config.yaml"
    config_path.write_text(yaml.safe_dump(dict(config, task=task, seed=seed), sort_keys=False, indent=4))
    result = {"robot": robot, "task": task, "seed": seed, "success": False,
              "output": str(job_dir / "output.log")}
    try:
        with (job_dir / "output.log").open("w") as output:
            process = subprocess.run(
                [sys.executable, "-m", "evaluation", "--eval-config", str(config_path),
                 *flags, "--log-dir", str(job_dir / "runs"), "--port", str(port)],
                cwd=ROOT, stdout=output, stderr=subprocess.STDOUT, check=False,
            )
        result["returncode"] = process.returncode
        reports = list((job_dir / "runs").rglob("report.json"))
        if process.returncode != 0:
            result["error"] = f"Runner exited with code {process.returncode}"
        elif len(reports) != 1:
            result["error"] = f"Expected one episode report, found {len(reports)}"
        else:
            report = json.loads(reports[0].read_text())
            if type(report.get("success")) is not bool:
                raise ValueError("Episode report has no boolean success field")
            result.update(success=report["success"], report=str(reports[0]))
    except (OSError, ValueError) as exc:
        result["error"] = str(exc)
    return result


def score_table(results):
    """Report per-task success percentages, keeping execution failures in totals."""
    lines = [f"{'Task':<22} {'Success / Runs':>14} {'Success (%)':>12}"]
    for task in dict.fromkeys(item["task"] for item in results):
        group = [item for item in results if item["task"] == task]
        successes = sum(item["success"] for item in group)
        lines.append(f"{task:<22} {successes:>6} / {len(group):<5} {100 * successes / len(group):>12.2f}")
    successes = sum(item["success"] for item in results)
    percent = 100 * successes / len(results) if results else 0.0
    lines.append(f"{'Overall':<22} {successes:>6} / {len(results):<5} {percent:>12.2f}")
    return "\n".join(lines)


def main(argv=None):
    load_dotenv(ROOT / ".env", override=False)
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.num_workers < 1:
        parser.error("--num-workers must be positive")
    if not args.model:
        parser.error("Provide --model or OPENAI_MODEL")
    try:
        config = load_config(args.eval_config)
        if config["benchmark"] != "robosuite":
            raise ValueError("Base config must use benchmark: robosuite")
        if config.get("task_suite", "robosuite") != "robosuite":
            raise ValueError("task_suite must be robosuite")
        config.update(task_suite="robosuite", robot=robot_name(args.robot or config.get("robot", "panda")))
        seeds = args.seeds if args.seeds is not None else [config.get("seed", 0)]
        if any(type(seed) is not int or seed < 0 for seed in seeds):
            raise ValueError("Seeds must be nonnegative integers")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    jobs = list(dict.fromkeys((task, seed) for task in args.tasks for seed in seeds))
    if not args.no_viewer and not 1 <= args.port <= 65536 - len(jobs):
        parser.error(f"--port must leave room for {len(jobs)} consecutive viewer ports")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    directory = args.log_dir.expanduser().absolute() / "robosuite-batch" / f"{stamp}-{uuid4()}"
    directory.mkdir(parents=True)
    print(f"Batch logs: {directory}", flush=True)
    flags = runner_arguments(args)
    results = []
    with ThreadPoolExecutor(max_workers=args.num_workers) as executor:
        futures = [executor.submit(evaluate_job, config, flags, directory, task, seed, args.port + index)
                   for index, (task, seed) in enumerate(jobs)]
        with tqdm(total=len(jobs), desc=f"robosuite / {config['robot']}", unit="eval") as progress:
            for future in as_completed(futures):
                results.append(future.result())
                progress.set_postfix(success=sum(item["success"] for item in results),
                                     errors=sum("error" in item for item in results))
                progress.update()
    results.sort(key=lambda result: jobs.index((result["task"], result["seed"])))
    table = score_table(results)
    (directory / "results.json").write_text(json.dumps(results, indent=4) + "\n")
    (directory / "scores.txt").write_text(table + "\n")
    print(f"\nRobot: {config['robot']} (PandaGripper)\n" + table)
    errors = [result for result in results if "error" in result]
    if errors:
        print(f"\n{len(errors)} evaluations failed to run; counted as unsuccessful. See results.json and output.log files.")
    print(f"\nResults: {directory / 'results.json'}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
