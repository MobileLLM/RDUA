"""Check suite routing, layout enforcement, feedback, and worker containment."""

from __future__ import annotations

import json
import hashlib
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from codesign.evaluation.catalog import PACKAGE, module_catalog, resolve_suite, validate_modules
from codesign.evaluation.runner import candidate_files, candidate_mode, evaluate, run_worker


class EvaluationTests(unittest.TestCase):
    """Exercise contracts without requiring expensive full task trajectories."""

    def setUp(self):
        """Create an isolated candidate directory."""
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.candidate = Path(self.temp.name)
        self.suite = resolve_suite("robosuite", seeds=[0], max_steps=1)

    def artifacts(self, mode):
        """Create the required layout with simple placeholder files."""
        for task in self.suite["tasks"]:
            directory = self.candidate / "tasks" / task["id"]
            directory.mkdir(parents=True, exist_ok=True)
            (directory / "controller.py").write_text("class Controller: pass\n")
            hardware = directory if mode == "task-level" else self.candidate
            (hardware / "robot.yaml").write_text("{}\n")
            (hardware / "mount.yaml").write_text("{}\n")

    def test_registry_membership(self):
        """Suite task membership must exactly match the installed registry."""
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        self.assertEqual([item["id"] for item in self.suite["tasks"]],
                         [cls.TASK_ID for cls in TASK_REGISTRY["robosuite"]])
        with self.assertRaises(ValueError):
            resolve_suite("cube_lift")

    def test_task_layout(self):
        """Task-level hardware is resolved per task, never from the candidate root."""
        self.artifacts("task-level")
        self.assertEqual(candidate_mode(self.candidate, self.suite), "task-level")
        for task in self.suite["tasks"]:
            self.assertEqual(candidate_files(self.candidate, self.suite, task, "task-level")["robot"].parent.name, task["id"])

    def test_workspace_layout_and_override_rejection(self):
        """Workspace-level tasks share hardware and reject per-task overrides."""
        self.artifacts("workspace-level")
        self.assertEqual(candidate_mode(self.candidate, self.suite), "workspace-level")
        for task in self.suite["tasks"]:
            self.assertEqual(candidate_files(self.candidate, self.suite, task, "workspace-level")["robot"].parent, self.candidate)
        (self.candidate / "tasks" / "cube_stack" / "robot.yaml").write_text("{}")
        with self.assertRaises(ValueError):
            candidate_files(self.candidate, self.suite, self.suite["tasks"][0], "workspace-level")

    def test_catalog_rejects_unknown_gripper(self):
        """The simulator's permissive placeholder fallback must not permit invented modules."""
        self.assertTrue(module_catalog()["joint_profiles"])
        with self.assertRaises(ValueError):
            validate_modules({"modules": [{"type": "gripper", "profile": "made_up"}]})

    def test_missing_files_count_all_tasks_and_seeds(self):
        """Missing artifacts produce feedback and zero success, never a smaller denominator."""
        path = evaluate("robosuite", self.candidate, "task-level", seeds=[0, 1], max_steps=1)
        report = json.loads(path.read_text())
        self.assertEqual(report["metrics"]["episode_count"], 4)
        self.assertEqual(report["metrics"]["error_count"], 4)
        self.assertEqual(report["metrics"]["success_rate"], 0)
        self.assertIsNone(report["metrics"]["module_cost"])
        self.assertIsNone(report["metrics"]["effort_efficiency"])
        self.assertTrue((path.parent / "feedback.md").is_file())

    def test_robot_schema_error(self):
        """Malformed hardware is reported before constructing a simulator."""
        self.artifacts("workspace-level")
        path = evaluate("robosuite", self.candidate, seeds=[0], max_steps=1)
        report = json.loads(path.read_text())
        self.assertTrue(all(task["episodes"][0]["stage"] == "robot_dsl" for task in report["tasks"]))

    def test_evaluation_replaces_old_results_and_uses_flat_task_paths(self):
        """Reruns remove stale seeds and tasks without creating input copies."""
        path = evaluate("robosuite", self.candidate, "task-level", seeds=[0, 1], max_steps=1)
        self.assertEqual(path, self.candidate / "eval" / "summary.json")
        stale = path.parent / "removed_task"
        stale.mkdir()
        (stale / "old.log").write_text("stale")
        rerun = evaluate("robosuite", self.candidate, "task-level", seeds=[0], max_steps=1)
        self.assertEqual(path, rerun)
        self.assertFalse(stale.exists())
        self.assertFalse((path.parent / "inputs").exists())
        self.assertFalse((path.parent / "tasks").exists())
        for task in self.suite["tasks"]:
            directory = path.parent / task["id"]
            self.assertTrue((directory / "summary.json").is_file())
            self.assertTrue((directory / "seed_0" / "episode.json").is_file())
            self.assertFalse((directory / "seed_1").exists())

    def test_workers_read_task_artifacts_directly(self):
        """Worker requests refer to candidate sources, with matching source hashes."""
        self.artifacts("workspace-level")
        result = {"status": "completed", "success": False, "module_cost": 12,
                  "effort_efficiency": 2, "seed": 0}
        with patch("codesign.evaluation.runner.run_worker", return_value=result) as worker:
            path = evaluate("robosuite", self.candidate, seeds=[0])
        report = json.loads(path.read_text())
        for call in worker.call_args_list:
            request, output, _ = call.args
            task_id = request["task"]["id"]
            self.assertEqual(Path(request["files"]["controller"]),
                             self.candidate / "tasks" / task_id / "controller.py")
            self.assertEqual(output, self.candidate / "eval" / task_id / "seed_0")
        for name, digest in report["artifact_hashes"].items():
            self.assertEqual(hashlib.sha256((self.candidate / name).read_bytes()).hexdigest(), digest)

    def test_default_parallelism_bounds_tasks_and_preserves_seed_order(self):
        """Ten task workers overlap, with sequential seeds and stable reports."""
        self.suite["tasks"] = [dict(self.suite["tasks"][0], id=f"task_{i}") for i in range(12)]
        self.suite["seeds"] = [0, 1]
        self.artifacts("workspace-level")
        lock = threading.Lock()
        release = threading.Event()
        active, peak = 0, 0
        calls = {task["id"]: [] for task in self.suite["tasks"]}

        def worker(request, output, timeout):
            nonlocal active, peak
            with lock:
                active += 1
                peak = max(peak, active)
                calls[request["task"]["id"]].append(request["seed"])
                if active == 10:
                    release.set()
            if not release.wait(timeout=10):
                raise RuntimeError("Tasks did not execute concurrently")
            with lock:
                active -= 1
            return {"status": "completed", "success": False, "seed": request["seed"]}

        with patch("codesign.evaluation.runner.resolve_suite", return_value=self.suite), \
                patch("codesign.evaluation.runner.run_worker", side_effect=worker):
            report = json.loads(evaluate("robosuite", self.candidate).read_text())
        self.assertEqual(report["status"], "completed")
        self.assertEqual(report["workers"], 10)
        self.assertEqual(peak, 10)
        self.assertEqual([task["id"] for task in report["tasks"]], list(calls))
        self.assertTrue(all(seeds == [0, 1] for seeds in calls.values()))
        self.assertEqual(report["metrics"]["episode_count"], 24)

    def test_invalid_workers_preserve_previous_results(self):
        """Reject invalid concurrency before replacing evaluation artifacts."""
        output = self.candidate / "eval"
        output.mkdir()
        marker = output / "keep"
        marker.write_text("previous result")
        for workers in (0, -1, True, 1.5):
            with self.assertRaisesRegex(ValueError, "workers"):
                evaluate("robosuite", self.candidate, workers=workers)
            self.assertTrue(marker.exists())

    def test_eval_symlink_is_rejected_without_deleting_target(self):
        """Replacing results must never delete an external symlink target."""
        with tempfile.TemporaryDirectory() as external:
            marker = Path(external) / "keep.txt"
            marker.write_text("keep")
            (self.candidate / "eval").symlink_to(external, target_is_directory=True)
            with self.assertRaisesRegex(ValueError, "symlink"):
                evaluate("robosuite", self.candidate)
            self.assertEqual(marker.read_text(), "keep")

    def test_global_error_is_logged(self):
        """Unknown suites preserve a configuration error in the candidate directory."""
        report = json.loads(evaluate("unknown", self.candidate).read_text())
        self.assertEqual(report["errors"][0]["stage"], "suite_config")

    def test_timeout_preserves_progress(self):
        """A stuck episode is terminated and retains the last recorded stage."""
        self.artifacts("workspace-level")
        files = candidate_files(self.candidate, self.suite, self.suite["tasks"][0], "workspace-level")
        report = run_worker({"suite": self.suite, "task": self.suite["tasks"][0], "seed": 0,
                             "files": {key: str(value) for key, value in files.items()}},
                            self.candidate / "timeout", 0.001)
        self.assertEqual(report["errors"][-1]["type"], "Timeout")
        self.assertFalse(report["success"])

    def test_aggregation_preserves_upstream_metrics(self):
        """Use suite macro averages and count shared hardware once in design totals."""
        self.artifacts("workspace-level")
        results = [
            {"status": "completed", "success": True, "module_cost": 12, "effort_efficiency": 2, "seed": 0},
            {"status": "completed", "success": False, "module_cost": 12, "effort_efficiency": 6, "seed": 0},
        ]
        with patch("codesign.evaluation.runner.run_worker", side_effect=results):
            report = json.loads(evaluate("robosuite", self.candidate, seeds=[0], workers=1).read_text())
        self.assertEqual(report["metrics"]["success_rate"], 0.5)
        self.assertEqual(report["metrics"]["module_cost"], 12)
        self.assertEqual(report["metrics"]["total_design_module_cost"], 12)
        self.assertEqual(report["metrics"]["effort_efficiency"], 4)


if __name__ == "__main__":
    unittest.main()
