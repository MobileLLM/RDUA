"""Batch discovery, scoring and playback without simulators or model services."""

import json
from pathlib import Path
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.parse import urlencode
from urllib.request import urlopen

import yaml

from evaluation.logger.recording import write_json
from evaluation.logger.viewer import HistoryViewer


class BatchViewerTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def job(self, benchmark, batch, label, environment, report=None):
        job = self.root / (benchmark + "-batch") / batch / label
        job.mkdir(parents=True)
        (job / "eval_config.yaml").write_text(yaml.safe_dump(environment))
        (job / "output.log").write_text("worker output")
        if report is not None:
            recording = job / "runs" / benchmark / environment["task_suite"] / str(environment["task"]) / "episode-id"
            recording.mkdir(parents=True)
            write_json(recording / "config.json", {"environment": environment})
            write_json(recording / "report.json", report)
            return recording

    def fetch(self, viewer, path, **query):
        if query:
            path += "?" + urlencode(query)
        with urlopen(viewer.url + path, timeout=5) as response:
            return response.read()

    def batch(self, viewer, benchmark, batch):
        return json.loads(self.fetch(viewer, "/api/batch", benchmark=benchmark, id=batch))

    def test_libero_scores_include_execution_errors_and_keep_seeds_separate(self):
        suite = "libero_goal_swap"
        environment = dict(benchmark="libero-pro", task_suite=suite, task=2)
        recording = self.job("libero-pro", "batch-a", f"{suite}/2/seed_0", dict(environment, seed=0),
                             {"success": True, "reason": "success"})
        self.job("libero-pro", "batch-a", f"{suite}/2/seed_1", dict(environment, seed=1))
        self.job("libero-pro", "batch-a", f"{suite}/2/seed_2", dict(environment, seed=2))
        self.job("libero-pro", "batch-a", "libero_object_task/0/seed_0",
                 dict(environment, task_suite="libero_object_task", task=0),
                 {"success": False, "reason": "step_limit"})
        # Absolute report paths are intentionally stale: batches must survive moving.
        write_json(self.root / "libero-pro-batch/batch-a/results.json", [
            dict(suite="goal", variant="swap", task=2, seed=0, success=True, report="/old/root/report.json"),
            dict(suite="goal", variant="swap", task=2, seed=1, success=False, error="Runner exited with code 1"),
        ])
        self.job("libero-pro", "batch-b", f"{suite}/2/seed_0", environment, {"success": False})
        with HistoryViewer(self.root, port=0) as viewer:
            batches = json.loads(self.fetch(viewer, "/api/batches", benchmark="libero-pro"))
            self.assertEqual(batches, [{"id": "batch-b"}, {"id": "batch-a"}])
            data = self.batch(viewer, "libero-pro", "batch-a")
            self.assertEqual(data["overall"], dict(total=4, completed=3, successes=1, errors=1,
                                                  pending=1, success_rate=1 / 3))
            goal = data["statistics"][0]
            self.assertEqual((goal["task_suite"], goal["success_rate"], goal["pending"]), (suite, 0.5, 1))
            seeds = {episode["seed"]: episode for episode in data["episodes"] if episode["task_suite"] == suite}
            self.assertEqual(seeds["0"]["id"], recording.relative_to(self.root).as_posix())
            self.assertIsNone(seeds["1"]["id"])
            self.assertIsNone(seeds["2"]["success"])
            playback = json.loads(self.fetch(viewer, "/api/run", id=seeds["0"]["id"]))
            self.assertTrue(playback["outcome"]["success"])
            self.assertEqual(self.fetch(viewer, seeds["1"]["files"]["output.log"]), b"worker output")
            self.assertEqual(self.batch(viewer, "libero-pro", "batch-b")["overall"]["success_rate"], 0)

    def test_byorobotsim_groups_by_suite_and_robot_with_pending_manifest_jobs(self):
        entries = []
        for workspace, robot, layout, style, task, seed, success in (
            ("workstation_desk", "franka", "layout01", "style01", "lamp", 0, True),
            ("workstation_desk", "franka", "layout02", "style02", "lamp", 1, False),
            ("workstation_desk", "piper", "layout01", "style01", "lamp", 0, False),
            ("pantry", "piper", "layout01", "style01", "bottle", 0, None),
        ):
            label = f"{workspace}/{robot}/{layout}/{style}/{task}/seed_{seed}"
            suite = "workstation_assistant" if workspace == "workstation_desk" else "pantry_assistant"
            report = {"success": success, "reason": "done"} if success is not None else None
            self.job("byorobotsim", "batch-a", label,
                     dict(task_suite=suite, robot=f"/robots/{robot}.yaml", task=task, seed=seed), report)
            entries.append(dict(episode=label, config="/stale/config.yaml"))
        write_json(self.root / "byorobotsim-batch/batch-a/manifest.json", entries)
        with HistoryViewer(self.root, port=0) as viewer:
            for path in ("/", "/libero-pro", "/byorobotsim", "/byorobotsim/", "/history.js", "/history.css"):
                self.assertTrue(self.fetch(viewer, path))
            data = self.batch(viewer, "byorobotsim", "batch-a")
            groups = {(group["task_suite"], group["robot"]): group for group in data["statistics"]}
            self.assertEqual(len(groups), 3)
            self.assertEqual(groups["workstation_assistant", "franka"]["success_rate"], 0.5)
            self.assertEqual(groups["workstation_assistant", "piper"]["success_rate"], 0)
            self.assertIsNone(groups["pantry_assistant", "piper"]["success_rate"])
            self.assertEqual(data["overall"]["pending"], 1)
            franka = [episode for episode in data["episodes"] if episode["robot"] == "franka"]
            self.assertEqual({(episode["layout"], episode["style"], episode["seed"]) for episode in franka},
                             {("layout01", "style01", "0"), ("layout02", "style02", "1")})

    def test_batch_routes_reject_unknown_benchmarks_traversal_and_symlinks(self):
        self.job("libero-pro", "batch-a", "libero_goal_swap/0/seed_0", {"task_suite": "libero_goal_swap"})
        write_json(self.root / "libero-pro-batch/batch-a/manifest.json", [{"episode": "../../../outside"}])
        with tempfile.TemporaryDirectory() as outside:
            (self.root / "libero-pro-batch/outside").symlink_to(outside, target_is_directory=True)
            with HistoryViewer(self.root, port=0) as viewer:
                batches = json.loads(self.fetch(viewer, "/api/batches", benchmark="libero-pro"))
                self.assertEqual(batches, [{"id": "batch-a"}])
                self.assertEqual(self.batch(viewer, "libero-pro", "batch-a")["overall"]["total"], 1)
                for query in (dict(benchmark="other", id="batch-a"),
                              dict(benchmark="libero-pro", id=".."),
                              dict(benchmark="libero-pro", id="batch-a/libero_goal_swap"),
                              dict(benchmark="libero-pro", id="outside")):
                    with self.assertRaises(HTTPError) as error:
                        self.fetch(viewer, "/api/batch", **query)
                    self.assertEqual(error.exception.code, 404)

    def test_empty_batches_and_reports_remain_visible_while_results_are_being_written(self):
        with HistoryViewer(self.root, port=0) as viewer:
            self.assertEqual(json.loads(self.fetch(viewer, "/api/batches", benchmark="libero-pro")), [])
            directory = self.root / "libero-pro-batch/empty"
            directory.mkdir(parents=True)
            self.assertIsNone(self.batch(viewer, "libero-pro", "empty")["overall"]["success_rate"])
            self.job("libero-pro", "running", "libero_goal_swap/0/seed_0",
                     dict(task_suite="libero_goal_swap", task=0),
                     dict(success=False, error="worker disconnected"))
            (self.root / "libero-pro-batch/running/results.json").write_text('[{"suite":')
            data = self.batch(viewer, "libero-pro", "running")
            self.assertEqual(data["overall"], dict(total=1, completed=1, successes=0, errors=1,
                                                  pending=0, success_rate=0))
            self.assertEqual(data["episodes"][0]["error"], "worker disconnected")


if __name__ == "__main__":
    unittest.main()
