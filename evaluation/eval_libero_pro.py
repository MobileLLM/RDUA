"""Evaluate all 60 LIBERO-Pro task and position perturbations concurrently."""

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
from evaluation.runner import build_parser as runner_parser


SUITES = ("object", "goal", "spatial")
VARIANTS = ("swap", "task")


def build_parser():
    parser = runner_parser()
    parser.description = __doc__
    action = next(action for action in parser._actions if action.dest == "eval_config")
    action.required = False
    action.default = ROOT / "evaluation/configs/libero/libero-pro.yaml"
    action.help = "Base environment YAML; suite and task are replaced for the sweep"
    parser.add_argument("--num-workers", "--num_workers", type=int, default=8,
                        help="Number of concurrent evaluations (default: 8)")
    parser.add_argument("--suites", nargs="+", choices=SUITES, default=list(SUITES))
    parser.add_argument("--variants", nargs="+", choices=VARIANTS, default=list(VARIANTS))
    parser.add_argument("--tasks", nargs="+", type=int, choices=range(10), default=list(range(10)))
    parser.add_argument("--seeds", nargs="+", type=int, default=[0],
                        help="Random seeds to evaluate for each task (default: 0)")
    return parser


def runner_arguments(args):
    """Forward runner options without duplicating their definitions or defaults."""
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


def evaluate_job(config, flags, directory, suite, variant, task, port, seed=0):
    job_dir = directory / f"libero_{suite}_{variant}" / str(task) / f"seed_{seed}"
    job_dir.mkdir(parents=True)
    config_path = job_dir / "eval_config.yaml"
    config_path.write_text(yaml.safe_dump(dict(config, task_suite=f"libero_{suite}_{variant}",
                                             task=str(task), seed=seed), sort_keys=False, indent=4))
    result = {"suite": suite, "variant": variant, "task": task, "seed": seed, "success": False,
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
    """Success percentages; failed evaluations remain in the denominator."""
    scores = {}
    for suite in (*SUITES, "Overall"):
        selected = [result for result in results if suite == "Overall" or result["suite"] == suite]
        for label, variant in (("Pos", "swap"), ("Task", "task"), ("All", None)):
            group = [result for result in selected if variant is None or result["variant"] == variant]
            scores[suite, label] = 100 * sum(result["success"] for result in group) / len(group) if group else 0.0
    columns = [(suite, label) for suite in SUITES for label in ("Pos", "Task")]
    columns += [("Overall", label) for label in ("Pos", "Task", "All")]
    header = " | ".join([*(f"{'libero-' + suite:^15}" for suite in SUITES), f"{'Overall':^24}"])
    labels = " | ".join([*(f"{'Pos':>6} {'Task':>8}" for _ in SUITES),
                         f"{'Pos':>6} {'Task':>8} {'All':>8}"])
    values = [f"{scores[suite, label]:6.2f}" for suite, label in columns]
    row = " | ".join([*(f"{values[index]} {values[index + 1]:>8}" for index in (0, 2, 4)),
                      f"{values[6]} {values[7]:>8} {values[8]:>8}"])
    return "\n".join((header, labels, "-" * len(header), row))


def main(argv=None):
    load_dotenv(ROOT / ".env", override=False)
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.num_workers < 1:
        parser.error("--num-workers must be positive")
    if not args.model:
        parser.error("Provide --model or OPENAI_MODEL")
    jobs = list(dict.fromkeys((suite, variant, task, seed)
                for suite in args.suites for variant in args.variants
                for task in args.tasks for seed in args.seeds))
    if not args.no_viewer and not 1 <= args.port <= 65536 - len(jobs):
        parser.error(f"--port must leave room for {len(jobs)} consecutive viewer ports")
    try:
        config = load_config(args.eval_config)
        if config["benchmark"] != "libero-pro":
            raise ValueError("Base config must use benchmark: libero-pro")
        if config.get("bddl_file") or config.get("init_state_file"):
            raise ValueError("Explicit bddl_file/init_state_file cannot be used in a suite sweep")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    directory = args.log_dir.expanduser().absolute() / "libero-pro-batch" / f"{stamp}-{uuid4()}"
    directory.mkdir(parents=True)
    print(f"Batch logs: {directory}", flush=True)
    flags = runner_arguments(args)
    results = []
    with ThreadPoolExecutor(max_workers=args.num_workers) as executor:
        futures = [executor.submit(evaluate_job, config, flags, directory, *job[:3], args.port + index, job[3])
                   for index, job in enumerate(jobs)]
        with tqdm(total=len(jobs), desc="LIBERO-Pro", unit="eval") as progress:
            for future in as_completed(futures):
                result = future.result()
                results.append(result)
                progress.set_postfix(success=sum(item["success"] for item in results),
                                     errors=sum("error" in item for item in results))
                progress.update()
    results.sort(key=lambda result: jobs.index((result["suite"], result["variant"], result["task"],
                                               result["seed"])))
    table = score_table(results)
    (directory / "results.json").write_text(json.dumps(results, indent=4) + "\n")
    (directory / "scores.txt").write_text(table + "\n")
    print("\nSuccess rate (%)\n" + table)
    errors = [result for result in results if "error" in result]
    if errors:
        print(f"\n{len(errors)} evaluations failed to run; counted as unsuccessful. See results.json and output.log files.")
    print(f"\nResults: {directory / 'results.json'}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
