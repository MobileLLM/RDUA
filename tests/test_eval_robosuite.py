"""Robosuite config normalization, suite coverage, and failure accounting."""

from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import yaml

from evaluation.config import ROOT, WORKERS, load_config, normalize_config
from evaluation.eval_robosuite import build_parser, evaluate_job, main, runner_arguments, score_table
from evaluation.robosuite_tasks import SUITE_TASKS, robot_name
from evaluation.workers.robosuite import RobosuiteEnvironment


class RobosuiteConfigTests(unittest.TestCase):
    def test_robot_names_survive_loading_and_repeated_normalization(self):
        for robot, expected in (("panda", "Panda"), ("ur5", "UR5e"), ("UR5e", "UR5e"), ("iiwa", "IIWA")):
            with self.subTest(robot=robot), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "env.yaml"
                path.write_text(yaml.safe_dump({"benchmark": "robosuite", "robot": robot}))
                config = normalize_config(load_config(path))
                self.assertEqual(config["robot"], robot)
                self.assertEqual(robot_name(config["robot"]), expected)
        self.assertEqual(WORKERS["robosuite"][1], ROOT / "benchmark/.venv-robosuite/bin/python")
        config = normalize_config({"benchmark": "byorobotsim", "robot": "robot.yaml"}, base=ROOT)
        self.assertEqual(config["robot"], str(ROOT / "robot.yaml"))

    def test_invalid_options_fail_before_importing_simulator(self):
        for options in ({"robot": "missing"}, {"task": "TwoArmLift"}, {"task": "Wipe"},
                        {"steps": 0}, {"seed": -1}, {"cameras": "agentview"},
                        {"cameras": ["agentview", "agentview"]}, {"task_suite": "other"},
                        {"typo": 1}):
            with self.subTest(options=options), patch.dict("sys.modules", {"robosuite": None}):
                with self.assertRaises(ValueError):
                    RobosuiteEnvironment(options, "unused")


class RobosuiteBatchTests(unittest.TestCase):
    def test_runner_flags_are_forwarded(self):
        args = build_parser().parse_args(["--robot", "ur5", "--model", "test", "--no-viewer",
                                          "--worker-timeout", "42", "--joint-tools-only", "--num_workers", "2"])
        self.assertEqual(args.robot, "UR5e")
        flags = runner_arguments(args)
        self.assertIn("--joint-tools-only", flags)
        self.assertIn("--no-viewer", flags)
        self.assertEqual(flags[flags.index("--worker-timeout") + 1], "42.0")
        self.assertNotIn("--robot", flags)
        self.assertNotIn("--num-workers", flags)

    def test_default_suite_and_selected_tasks_seeds(self):
        for flags, expected in (([], [(task, 0) for task in SUITE_TASKS]),
                                (["--tasks", "lift", "Door", "Lift", "--seeds", "0", "7", "0"],
                                 [(task, seed) for task in ("Lift", "Door") for seed in (0, 7)])):
            with self.subTest(flags=flags), tempfile.TemporaryDirectory() as directory, \
                    patch("evaluation.eval_robosuite.evaluate_job", side_effect=lambda config, flags, root, task, seed, port: {
                        "robot": config["robot"], "task": task, "seed": seed, "success": True, "port": port,
                    }) as evaluate, patch("evaluation.eval_robosuite.tqdm"), redirect_stdout(io.StringIO()):
                status = main(["--model", "test", "--robot", "iiwa", "--no-viewer", "--log-dir", directory, *flags])
                self.assertEqual(status, 0)
                self.assertEqual(evaluate.call_count, len(expected))
                results = json.loads(next(Path(directory).rglob("results.json")).read_text())
                self.assertEqual([(r["task"], r["seed"]) for r in results], expected)
                self.assertEqual({r["robot"] for r in results}, {"IIWA"})
                self.assertEqual(len({r["port"] for r in results}), len(expected))

    def test_yaml_robot_and_seed_are_defaults(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "env.yaml"
            path.write_text(yaml.safe_dump({"benchmark": "robosuite", "robot": "ur5", "seed": 9}))
            with patch("evaluation.eval_robosuite.evaluate_job", side_effect=lambda config, flags, root, task, seed, port: {
                    "robot": config["robot"], "task": task, "seed": seed, "success": True,
            }) as evaluate, patch("evaluation.eval_robosuite.tqdm"), redirect_stdout(io.StringIO()):
                self.assertEqual(main(["--eval-config", str(path), "--model", "test", "--no-viewer",
                                       "--tasks", "Lift", "--log-dir", directory]), 0)
                self.assertEqual(evaluate.call_args.args[0]["robot"], "UR5e")
                self.assertEqual(evaluate.call_args.args[4], 9)

    def test_child_config_and_reports(self):
        for report, returncode, error in (({"success": True}, 0, False), ({"success": "true"}, 0, True),
                                          (None, 0, True), ({"success": True}, 2, True)):
            with self.subTest(report=report, returncode=returncode), tempfile.TemporaryDirectory() as directory:
                def run(command, **kwargs):
                    config = load_config(command[command.index("--eval-config") + 1])
                    self.assertEqual(config, {"benchmark": "robosuite", "robot": "UR5e", "task": "Stack", "seed": 7})
                    logs = Path(command[command.index("--log-dir") + 1])
                    logs.mkdir()
                    if report is not None:
                        (logs / "report.json").write_text(json.dumps(report))
                    return SimpleNamespace(returncode=returncode)

                with patch("evaluation.eval_robosuite.subprocess.run", side_effect=run):
                    result = evaluate_job({"benchmark": "robosuite", "robot": "UR5e"}, [],
                                          Path(directory), "Stack", 7, 8080)
                self.assertEqual("error" in result, error)
                self.assertEqual(result["success"], not error)

    def test_execution_errors_are_counted_and_exit_nonzero(self):
        self.assertIn("50.00", score_table([{"task": "Lift", "success": True},
                                            {"task": "Lift", "success": False, "error": "failed"}]))
        with tempfile.TemporaryDirectory() as directory, \
                patch("evaluation.eval_robosuite.evaluate_job", side_effect=lambda config, flags, root, task, seed, port: {
                    "robot": config["robot"], "task": task, "seed": seed, "success": False, "error": "failed",
                }), patch("evaluation.eval_robosuite.tqdm"), redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--model", "test", "--no-viewer", "--tasks", "Lift", "--log-dir", directory]), 1)

    def test_invalid_sweep_is_rejected_before_launch(self):
        for flags in (["--num-workers", "0"], ["--seeds", "-1"], ["--robot", "bad"],
                      ["--tasks", "Wipe"], ["--port", "65535"]):
            with self.subTest(flags=flags), patch("evaluation.eval_robosuite.evaluate_job") as evaluate:
                with redirect_stdout(io.StringIO()), self.assertRaises(SystemExit):
                    main(["--model", "test", *flags])
                evaluate.assert_not_called()


if __name__ == "__main__":
    unittest.main()
