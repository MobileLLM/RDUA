"""Check batch coverage, runner isolation, and score aggregation without models."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from evaluation.eval_libero_pro import build_parser, evaluate_job, main, runner_arguments, score_table


class LiberoProBatchTests(unittest.TestCase):
    def test_runner_options_are_forwarded(self):
        args = build_parser().parse_args(["--model", "test", "--no-viewer", "--worker-timeout", "42",
                                          "--joint-tools-only", "--num_workers", "3"])
        flags = runner_arguments(args)
        self.assertIn("--no-viewer", flags)
        self.assertIn("--joint-tools-only", flags)
        self.assertEqual(flags[flags.index("--worker-timeout") + 1], "42.0")
        self.assertNotIn("--num_workers", flags)
        self.assertEqual(args.num_workers, 3)
        self.assertEqual(build_parser().parse_args([]).num_workers, 8)
        self.assertEqual(args.seeds, [0])
        self.assertEqual(flags[flags.index("--reasoning-effort") + 1], "medium")

    def test_multiple_seeds_and_reasoning_effort(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch("evaluation.eval_libero_pro.evaluate_job", side_effect=lambda *args: {
                    "suite": args[3], "variant": args[4], "task": args[5],
                    "seed": args[7], "success": True,
                }) as evaluate, patch("evaluation.eval_libero_pro.tqdm"), redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--model", "test", "--no-viewer", "--log-dir", directory,
                                   "--suites", "goal", "--variants", "task", "--tasks", "1",
                                   "--seeds", "0", "7", "0", "--reasoning-effort", "high"]), 0)
            self.assertEqual(evaluate.call_count, 2)
            for call in evaluate.call_args_list:
                flags = call.args[1]
                self.assertEqual(flags[flags.index("--reasoning-effort") + 1], "high")
            results = json.loads(next(Path(directory).rglob("results.json")).read_text())
            self.assertEqual([result["seed"] for result in results], [0, 7])

    def test_selected_suites_variants_and_tasks_only(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch("evaluation.eval_libero_pro.evaluate_job", side_effect=lambda *args: {
                    "suite": args[3], "variant": args[4], "task": args[5], "seed": args[7], "success": True,
                }) as evaluate, patch("evaluation.eval_libero_pro.tqdm"), redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--model", "test", "--no-viewer", "--log-dir", directory,
                                   "--suites", "goal", "object", "--variants", "task",
                                   "--tasks", "1", "4", "1"]), 0)
            self.assertEqual(evaluate.call_count, 4)
            results = json.loads(next(Path(directory).rglob("results.json")).read_text())
            self.assertEqual({(r["suite"], r["variant"], r["task"]) for r in results}, {
                (suite, "task", task) for suite in ("goal", "object") for task in (1, 4)})

    def test_child_report_and_error_handling(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)

            def run(command, **kwargs):
                config_path = Path(command[command.index("--eval-config") + 1])
                self.assertIn("task_suite: libero_goal_swap", config_path.read_text())
                self.assertIn("task: '4'", config_path.read_text())
                self.assertIn("seed: 7", config_path.read_text())
                logs = Path(command[command.index("--log-dir") + 1])
                logs.mkdir()
                (logs / "report.json").write_text(json.dumps({"success": True}))
                return SimpleNamespace(returncode=0)

            with patch("evaluation.eval_libero_pro.subprocess.run", side_effect=run):
                result = evaluate_job({"benchmark": "libero-pro"}, ["--model", "test"],
                                      root, "goal", "swap", 4, 8080, 7)
            self.assertTrue(result["success"])
            self.assertEqual(result["seed"], 7)
            self.assertNotIn("error", result)
            with patch("evaluation.eval_libero_pro.subprocess.run", return_value=SimpleNamespace(returncode=2)):
                failed = evaluate_job({"benchmark": "libero-pro"}, [], root, "goal", "task", 4, 8081)
            self.assertFalse(failed["success"])
            self.assertIn("code 2", failed["error"])

    def test_sweep_covers_every_combination_and_prints_percentages(self):
        with tempfile.TemporaryDirectory() as directory:
            output = io.StringIO()
            barrier = threading.Barrier(8)
            lock = threading.Lock()
            started = 0
            active = 0
            maximum_active = 0

            def evaluate(config, flags, root, suite, variant, task, port, seed):
                nonlocal started, active, maximum_active
                with lock:
                    started += 1
                    first_group = started <= 8
                    active += 1
                    maximum_active = max(maximum_active, active)
                if first_group:
                    barrier.wait(timeout=5)
                with lock:
                    active -= 1
                return {"suite": suite, "variant": variant, "task": task,
                        "seed": seed, "success": variant == "swap", "port": port}

            with patch("evaluation.eval_libero_pro.evaluate_job", side_effect=evaluate), \
                    patch("evaluation.eval_libero_pro.tqdm"), redirect_stdout(output):
                status = main(["--model", "test", "--no-viewer", "--log-dir", directory])
            self.assertEqual(status, 0)
            self.assertEqual(maximum_active, 8)
            results = json.loads(next(Path(directory).rglob("results.json")).read_text())
            self.assertEqual(len(results), 60)
            self.assertEqual(len({(item["suite"], item["variant"], item["task"]) for item in results}), 60)
            self.assertEqual(len({item["port"] for item in results}), 60)
            self.assertIn("100.00", output.getvalue())
            self.assertIn("50.00", output.getvalue())
            self.assertIn("libero-object", output.getvalue())

    def test_failed_run_counts_in_denominator_and_returns_failure(self):
        results = [{"suite": "object", "variant": "swap", "success": True},
                   {"suite": "object", "variant": "swap", "success": False, "error": "failed"}]
        self.assertIn("50.00", score_table(results))
        with tempfile.TemporaryDirectory() as directory, \
                patch("evaluation.eval_libero_pro.evaluate_job",
                      side_effect=lambda config, flags, root, suite, variant, task, port, seed: {
                          "suite": suite, "variant": variant, "task": task,
                          "seed": seed, "success": False, "error": "failed"}), \
                patch("evaluation.eval_libero_pro.tqdm"), redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--model", "test", "--no-viewer", "--log-dir", directory]), 1)


if __name__ == "__main__":
    unittest.main()
