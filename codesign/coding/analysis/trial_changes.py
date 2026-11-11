"""Audit the exact runs cited by result.md; never execute archived agent commands.

Run from the repository root with:
    uv run python codesign/coding/analysis/trial_changes.py
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
from collections import Counter
from pathlib import Path
from statistics import mean, median

import yaml


KINDS = ("modular", "franka", "adaptive-franka")
LABELS = ("Modular", "Franka", "Adaptive Franka")
ROOT = Path(__file__).resolve().parents[3]


def read_json(path):
    return json.loads(path.read_text())


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, default=str).encode()).hexdigest()


def documents(robots, mount):
    """Compare parsed YAML, ignoring formatting/comments and mapping key order."""
    def parse(text):
        try:
            return yaml.safe_load(text)
        except yaml.YAMLError:
            return {"unparseable_yaml": text}

    return {**{name: parse(text) for name, text in robots.items()}, "mount.yaml": parse(mount)}


def differences(old, new, prefix=""):
    if isinstance(old, dict) and isinstance(new, dict):
        result = []
        for key in sorted(old.keys() | new.keys(), key=str):
            path = f"{prefix}/{key}"
            if key not in old or key not in new:
                result.append(path)
            else:
                result.extend(differences(old[key], new[key], path))
        return result
    if isinstance(old, list) and isinstance(new, list) and len(old) == len(new):
        return [p for i, (a, b) in enumerate(zip(old, new))
                for p in differences(a, b, f"{prefix}/{i}")]
    return [] if old == new else [prefix]


def write_csv(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def extract(root, result_md):
    # Select the cited snapshot, rather than silently switching to newer runs.
    paths = list(dict.fromkeys((result_md.parent / p).resolve() for p in
                 re.findall(r"\]\(([^)]+report\.json)\)", result_md.read_text())))
    sources = {}
    for summary in (root / ".log/codesign/coding/batches").glob("*/summary.json"):
        entries = read_json(summary)
        if isinstance(entries, list):
            for entry in entries:
                if isinstance(entry, dict) and "report" in entry and "source" in entry:
                    sources[Path(entry["report"]).resolve()] = Path(entry["source"]).resolve()

    trials, runs = [], []
    for selected_path in paths:
        selected = read_json(selected_path)
        kind = selected.get("robot_kind")
        if kind not in KINDS:
            continue
        source_path, chain = selected_path, []
        while source_path in sources:
            assert source_path not in chain, "Cyclic reevaluation provenance"
            chain.append(source_path)
            source_path = sources[source_path]
        original = read_json(source_path)
        assert original["submission_hashes"] == selected["submission_hashes"]
        run_dir = source_path.parent.parent
        config = read_json(run_dir / "config.json")
        private = run_dir / "sandbox/private"
        requests = sorted((private / "trials").glob("[0-9]*/request.json"))
        expected = original["trial_count"]
        assert len(requests) == expected, (source_path, len(requests), expected)
        run_id = f"{kind}/{selected['suite']}/{selected['layout']}"
        previous = None
        last_by_task = {}
        seen = set()
        last_new = 0
        run_trials = []
        for i, path in enumerate(requests, 1):
            request = read_json(path)
            assert request["trial"] == i == int(path.parent.name)
            candidate = documents(request["robots"], request["mount"])
            state = digest(candidate)
            changed = differences(previous, candidate) if previous is not None else []
            same_task_previous = last_by_task.get(request["task"])
            result_path = path.parent / "result.json"
            result = read_json(result_path) if result_path.exists() else {}
            new = state not in seen
            if new:
                last_new = i
            row = {
                "run_id": run_id, "robot_kind": kind, "suite": selected["suite"],
                "level": selected["suite"].split("-")[1], "layout": selected["layout"],
                "trial": i, "max_trials": config["max_trials"],
                "budget_fraction": i / config["max_trials"], "task": request["task"],
                "seed": request["seed"], "design_state_sha256": state,
                "design_change": "initial" if previous is None else "changed" if changed else "unchanged",
                "new_design_state": new,
                "mount_changed": any(p.startswith("/mount.yaml") for p in changed),
                "robot_changed": any(not p.startswith("/mount.yaml") for p in changed),
                "initial_pose_changed": any("initial_pose" in p for p in changed),
                "changed_yaml_paths": json.dumps(changed),
                "same_task_design_change": "first_for_task" if same_task_previous is None else
                    "unchanged" if same_task_previous == state else "changed",
                "controller_source_change": "unknown_no_trial_source_snapshot",
                "success": result.get("success"), "completed": result.get("completed"),
                "steps": result.get("steps"), "stop_reason": result.get("stop_reason", "missing_result"),
                "request_path": str(path.relative_to(root)),
                "result_path": str(result_path.relative_to(root)) if result_path.exists() else "",
            }
            trials.append(row)
            run_trials.append(row)
            previous = candidate
            seen.add(state)
            last_by_task[request["task"]] = state

        # The final frozen candidate may differ from every tested candidate.
        frozen = selected_path.parent / "submission"
        if not frozen.exists():
            frozen = selected_path.parent
        names = selected["submission_hashes"]
        hardware = {n: (frozen / n).read_text() for n in names
                    if n.endswith(".yaml") and n != "mount.yaml"}
        for name, expected_hash in names.items():
            assert hashlib.sha256((frozen / name).read_bytes()).hexdigest() == expected_hash
        final_state = digest(documents(hardware, (frozen / "mount.yaml").read_text()))
        final_episodes = selected["episodes"]
        assert all(e.get("score") in (0, 1) for e in final_episodes)
        hits = [t for t in run_trials if t["design_state_sha256"] == final_state]
        runs.append({
            "run_id": run_id, "robot_kind": kind, "suite": selected["suite"],
            "level": selected["suite"].split("-")[1], "layout": selected["layout"],
            "selected_report": str(selected_path.relative_to(root)),
            "original_report": str(source_path.relative_to(root)), "reevaluation_hops": len(chain),
            "trial_count": expected, "max_trials": config["max_trials"],
            "budget_used_fraction": expected / config["max_trials"],
            "unique_design_states": len(seen),
            "design_transitions": sum(t["design_change"] == "changed" for t in run_trials),
            "mount_transitions": sum(t["mount_changed"] for t in run_trials),
            "robot_transitions": sum(t["robot_changed"] for t in run_trials),
            "initial_pose_transitions": sum(t["initial_pose_changed"] for t in run_trials),
            "last_new_design_trial": last_new,
            "setup_errors": sum(t["stop_reason"] in ("setup_error", "invalid_task") for t in run_trials),
            "zero_step_trials": sum(t["steps"] == 0 for t in run_trials),
            "missing_trial_results": sum(t["stop_reason"] == "missing_result" for t in run_trials),
            "trial_successes": sum(t["success"] is True for t in run_trials),
            "final_success_rate": mean(e["score"] for e in final_episodes),
            "task_count": len(final_episodes),
            "final_design_seen_in_trials": bool(hits),
            "final_design_tasks_tested": len({t["task"] for t in hits}),
            "final_design_tasks_stepped": len({t["task"] for t in hits if (t["steps"] or 0) > 0}),
            "final_design_tested_all_tasks": {e["task"] for e in final_episodes} <= {t["task"] for t in hits},
            "final_design_stepped_all_tasks": {e["task"] for e in final_episodes} <=
                {t["task"] for t in hits if (t["steps"] or 0) > 0},
            "session_stop_reason": original["session"].get("stop_reason"),
            "session_elapsed_seconds": original["session"].get("elapsed_seconds"),
            "session_events_truncated": original["session"].get("events_truncated"),
        })
    assert Counter(r["robot_kind"] for r in runs) == dict.fromkeys(KINDS, 60)
    assert len({r["run_id"] for r in runs}) == len(runs)
    return trials, runs


def summarize(trials, runs):
    summaries = []
    for kind in KINDS:
        ts = [t for t in trials if t["robot_kind"] == kind]
        rs = [r for r in runs if r["robot_kind"] == kind]
        revisits = [t for t in ts if t["design_change"] != "initial"]
        summaries.append({
            "robot_kind": kind, "runs": len(rs), "trials": len(ts),
            "transitions": len(revisits),
            "design_changes": sum(t["design_change"] == "changed" for t in revisits),
            "design_change_rate": mean(t["design_change"] == "changed" for t in revisits),
            "mean_run_design_change_rate": mean(r["design_transitions"] / (r["trial_count"] - 1)
                                                for r in rs if r["trial_count"] > 1),
            "median_unique_designs": median(r["unique_design_states"] for r in rs),
            "median_trials": median(r["trial_count"] for r in rs),
            "budget_exhausted_runs": sum(r["trial_count"] == r["max_trials"] for r in rs),
            "setup_errors": sum(r["setup_errors"] for r in rs),
            "zero_step_trials": sum(r["zero_step_trials"] for r in rs),
            "missing_trial_results": sum(r["missing_trial_results"] for r in rs),
            "final_design_unseen_runs": sum(not r["final_design_seen_in_trials"] for r in rs),
            "final_design_not_all_tasks_reset_runs": sum(not r["final_design_tested_all_tasks"] for r in rs),
            "final_design_not_all_tasks_stepped_runs": sum(not r["final_design_stepped_all_tasks"] for r in rs),
            "macro_final_success_rate": mean(r["final_success_rate"] for r in rs),
        })
    return summaries


def budgets(trials, runs):
    rows = []
    for kind in KINDS:
        ts = [t for t in trials if t["robot_kind"] == kind]
        rs = [r for r in runs if r["robot_kind"] == kind]
        for budget in range(1, max(r["max_trials"] for r in rs) + 1):
            current = [t for t in ts if t["trial"] == budget]
            denominator = sum(r["max_trials"] >= budget for r in rs)
            counts = Counter(t["design_change"] for t in current)
            rows.append({"robot_kind": kind, "trial_budget": budget,
                         "eligible_runs": denominator, "observed_runs": len(current),
                         "initial": counts["initial"], "design_changed": counts["changed"],
                         "design_unchanged": counts["unchanged"], "not_used": denominator - len(current),
                         "change_rate_among_observed": counts["changed"] / len(current) if current else None})
    return rows


def figures(trials, runs, out):
    import matplotlib.pyplot as plt

    colors = dict(zip(KINDS, ("#277da1", "#f8961e", "#43aa8b")))
    labels = dict(zip(KINDS, LABELS))
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for kind in KINDS:
        group = [r for r in runs if r["robot_kind"] == kind]
        axes[0].hist([r["unique_design_states"] for r in group], bins=range(0, 52, 2),
                     histtype="step", linewidth=2, color=colors[kind], label=labels[kind])
        eligible = [r for r in group if r["trial_count"] > 1]
        final = [r["final_success_rate"] for r in eligible]
        axes[1].scatter([r["unique_design_states"] for r in eligible], final,
                        alpha=.65, s=24, color=colors[kind], label=labels[kind], edgecolors="none")
    axes[0].set(title="Distinct hardware designs tested", xlabel="Distinct design states per run",
                ylabel="Runs", xlim=(0, 50))
    axes[0].legend(frameon=False)
    axes[1].set(title="Design exploration and final success", xlabel="Distinct design states per run",
                ylabel="Final task success rate", ylim=(-.05, 1.05), xlim=(0, 50))
    axes[1].legend(frameon=False)
    fig.suptitle("Coding-run trial audit (60 suites/layouts per robot)", y=1.02)
    fig.tight_layout()
    fig.savefig(out / "design-exploration.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 4.2))
    for kind in KINDS:
        group = [t for t in trials if t["robot_kind"] == kind]
        rate = []
        for budget in range(2, 101):
            observed = [t for t in group if t["trial"] == budget]
            rate.append(mean(t["design_change"] == "changed" for t in observed) if observed else float("nan"))
        ax.plot(range(2, 101), rate, color=colors[kind], linewidth=2, label=labels[kind])
    ax.set(title="Hardware change rate at each trial number", xlabel="Trial number (first reset excluded)",
           ylabel="Fraction of observed runs changing hardware", ylim=(-.03, 1.03), xlim=(2, 100))
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(out / "changes-by-trial.png", dpi=180, bbox_inches="tight")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--output", type=Path, default=ROOT / "docs/coding/trial-change-analysis")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    trials, runs = extract(args.root, args.root / "codesign/coding/result/result.md")
    summary = summarize(trials, runs)
    for name, rows in (("trials", trials), ("runs", runs), ("summary", summary),
                       ("by_budget", budgets(trials, runs))):
        write_csv(args.output / f"{name}.csv", rows)
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    figures(trials, runs, args.output)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
