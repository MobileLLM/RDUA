"""Check shared suite setup, result retention, and finalization after design teardown."""

from contextlib import ExitStack, contextmanager
from dataclasses import fields
import io
import json
from pathlib import Path
import shutil
import tempfile
from threading import Barrier, get_ident
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from gymnasium import spaces
import numpy as np

from byorobotsim.controller import BaseController

from codesign.coding.config import RunConfig
from codesign.coding.cli import parse_args
from codesign.coding.evaluation import Evaluator
from codesign.coding.protocol.wire import json_measurements, send
from codesign.coding.run import run
from codesign.coding.sandbox import Sandbox
from codesign.coding.services.simulation import SimulationEpisode, SimulationService
from codesign.coding.task_suite import TaskSuite


EXAMPLES = Path(__file__).resolve().parents[1] / "docs/coding/examples"
SESSION = {"exit_code": None, "stop_reason": "manual_candidate"}


class _Controller(BaseController):
    log_truncated = log_failed = False

    def control(self, observation):
        return {"robot": np.zeros(1)}

    def close(self):
        self.closed = True


class _Environment:
    TASK_ID = "open_door"
    control_timestep = 0.02
    gym_config = SimpleNamespace(max_episode_time_sec=0.06)
    action_space = spaces.Dict({"robot": spaces.Box(-1, 1, shape=(1,), dtype=np.float64)})

    def __init__(self, failure=None):
        self.failure = failure
        self.steps = 0
        self.closed = False

    def reset(self, **kwargs):
        return {"joint_effort": np.zeros(1)}, {"success": False, "progress": 0.0}

    def step(self, action):
        if self.steps == 1 and self.failure is not None:
            raise self.failure
        self.steps += 1
        return (
            {"joint_effort": np.array([2.0])}, 1.5, False, self.steps == 3,
            {"success": False, "failure": False, "progress": self.steps / 3,
             "effort_efficiency": np.float64(0.25), "module_cost": 19.0},
        )

    def camera_frame(self, camera):
        return np.zeros((8, 8, 3), dtype=np.uint8)

    def close(self):
        self.closed = True


class CodingEvaluationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.config = RunConfig(
            suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
            output=Path(self.temporary.name) / "run", episode_seconds=0.06, score_seeds=(100, 101),
            score_workers=1,
        )
        with Sandbox(self.config.sandbox_dir) as sandbox:
            self.suite = TaskSuite(self.config, sandbox)
        self.evaluator = Evaluator(self.config, self.suite)

    def candidate(self):
        design = self.config.sandbox_dir / "work/design"
        for name in ("robot_1.yaml", "mount.yaml"):
            shutil.copyfile(EXAMPLES / name, design / name)
        (design / "controllers").mkdir()
        for task in self.suite.tasks:
            shutil.copyfile(EXAMPLES / "hold_controller.py", design / f"controllers/{task}.py")
        return design

    @contextmanager
    def simulation(self, failure=None, video_failure=False):
        environments, controllers = [], []

        def environment(*args, **kwargs):
            env = _Environment(failure)
            environments.append(env)
            return env

        def controller(context, *args, **kwargs):
            instance = _Controller(context)
            controllers.append(instance)
            return instance

        writer, reader = MagicMock(), MagicMock()
        reader.__enter__.return_value.get_data.return_value = np.zeros((8, 8, 3), dtype=np.uint8)
        if video_failure:
            writer.append_data.side_effect = OSError("encoder failed")
        with (
            patch.object(self.suite, "make_environment", side_effect=environment),
            patch.object(self.suite, "controller_context", return_value={"episode_seed": 100}),
            patch("codesign.coding.evaluation.evaluator.IsolatedController", side_effect=controller),
            patch("codesign.coding.evaluation.evaluator.imageio.get_writer", return_value=writer),
            patch("codesign.coding.evaluation.evaluator.imageio.get_reader", return_value=reader),
        ):
            yield environments, controllers

    def parallel_candidate(self):
        self.config = RunConfig(
            suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
            output=Path(self.temporary.name) / "parallel", episode_seconds=0.06,
            score_seeds=(100, 101), score_workers=2,
        )
        with Sandbox(self.config.sandbox_dir) as sandbox:
            self.suite = TaskSuite(self.config, sandbox)
        self.evaluator = Evaluator(self.config, self.suite)
        self.candidate()

    def test_parallel_episodes_overlap_and_publish_in_order_on_the_calling_thread(self):
        self.parallel_candidate()
        caller, barrier, events, ownership, callback_threads = get_ident(), Barrier(2), [], [], []

        def progress(kind, data):
            callback_threads.append(get_ident())
            events.append((kind, data))

        self.evaluator.on_progress = progress
        with self.simulation() as (environments, controllers):
            factory = self.suite.make_environment.side_effect

            def environment(task, *args, **kwargs):
                env = factory(task, *args, **kwargs)
                env.TASK_ID = task
                creator, step, close = get_ident(), env.step, env.close

                def first_step(action):
                    if env.steps == 0:
                        barrier.wait(timeout=5)
                    return step(action)

                def close_in_owner():
                    ownership.append((creator, get_ident()))
                    close()

                env.step, env.close = first_step, close_in_owner
                return env

            self.suite.make_environment.side_effect = environment
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed")
        self.assertEqual(report["score_workers"], 2)
        self.assertGreaterEqual(report["scoring_wall_seconds"], max(
            row["timing_seconds"]["total"] for row in report["episodes"]
        ))
        self.assertEqual([(row["task"], row["seed"]) for row in report["episodes"]], [
            (task, seed) for task in self.suite.tasks for seed in self.config.score_seeds
        ])
        self.assertEqual(len(environments), 4)
        self.assertTrue(all(env.closed for env in environments))
        self.assertTrue(all(controller.closed for controller in controllers))
        self.assertTrue(all(creator == closer and creator != caller for creator, closer in ownership))
        self.assertEqual(len({creator for creator, _ in ownership}), 2)
        self.assertEqual(sum(kind == "score_started" for kind, _ in events), 4)
        self.assertEqual(sum(kind == "score_finished" for kind, _ in events), 4)
        self.assertEqual(sum(kind == "score_step" for kind, _ in events), 12)
        self.assertEqual(set(callback_threads), {caller})
        self.assertTrue(all(row["reward"] == 4.5 and row["video_frames"] == 3 for row in report["episodes"]))
        saved = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(saved["episodes"], report["episodes"])

    def test_parallel_interruption_cancels_workers_and_retains_partial_measurements(self):
        self.parallel_candidate()
        caller, callbacks, controllers = get_ident(), [], []

        def progress(kind, data):
            callbacks.append(get_ident())
            if kind == "score_step":
                raise KeyboardInterrupt

        def controller(context, *args, cancelled=None):
            instance = _Controller(context)

            def control(obs):
                if np.any(obs["joint_effort"]):
                    if not cancelled.wait(timeout=5):
                        raise RuntimeError("Cancellation was never delivered")
                    raise KeyboardInterrupt
                return {"robot": np.zeros(1)}

            instance.control = control
            controllers.append(instance)
            return instance

        self.evaluator.on_progress = progress
        with (
            self.simulation() as (environments, _),
            patch("codesign.coding.evaluation.evaluator.IsolatedController", side_effect=controller),
        ):
            with self.assertRaises(KeyboardInterrupt):
                self.evaluator.finalize(SESSION)
        self.assertTrue(controllers)
        self.assertTrue(all(env.closed for env in environments))
        self.assertTrue(all(instance.closed for instance in controllers))
        self.assertEqual(set(callbacks), {caller})
        report = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(report["status"], "interrupted")
        self.assertTrue(all(row["stop_reason"] == "interrupted" for row in report["episodes"]))
        partial = [row for row in report["episodes"] if row["steps"]]
        self.assertTrue(partial)
        self.assertTrue(all(row["steps"] == 1 and row["reward"] == 1.5 for row in partial))

    def test_parallel_environment_errors_keep_scoring_other_episodes(self):
        self.parallel_candidate()
        with self.simulation(RuntimeError("physics failed")) as (environments, controllers):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        self.assertEqual(len(environments), 4)
        self.assertTrue(all(env.closed for env in environments))
        self.assertTrue(all(controller.closed for controller in controllers))
        self.assertTrue(all(row["stop_reason"] == "environment_error" and row["reward"] == 1.5
                            for row in report["episodes"]))

    def test_suite_exports_runtime_and_service_uses_validated_metadata(self):
        public = self.config.sandbox_dir / "public"
        self.assertEqual(self.suite.tasks, ("close_door", "open_door"))
        self.assertTrue((public / "controller_worker.py").is_file())
        self.assertTrue((public / "sdk/byorobotsim/controller/__init__.py").is_file())
        self.assertTrue((self.suite.sandbox.work / "AGENTS.md").is_file())
        with patch.object(Path, "read_text", side_effect=AssertionError("metadata reread")):
            service = SimulationService(self.config, self.suite.sandbox, self.suite)
        self.assertIs(service.tasks, self.suite.tasks)
        self.assertIs(service.hardware, self.suite.hardware)
        self.assertEqual(service.main_camera, self.suite.main_camera)

    def test_config_snapshot_contains_all_resolved_defaults(self):
        saved = json.loads((self.config.output / "config.json").read_text())
        self.assertEqual(set(saved), {field.name for field in fields(RunConfig)})
        self.assertEqual(saved, {
            "suite": "suite01-easy-1", "layout": "layout01", "style": "style01",
            "model": "unused", "output": str(self.config.output), "reasoning_effort": "high",
            "auth_file": None, "trial_seeds": [0], "score_seeds": [100, 101],
            "episode_seconds": 0.06, "wall_seconds": 3600, "max_trials": 100,
            "controller_timeout": 30, "robot_kind": "modular", "video_fps": 25,
            "score_workers": 1, "token_prices": None, "input_type": "ground_truth",
            "controller_api": "motion",
        })
        self.assertEqual({path.name for path in self.config.output.iterdir()},
                         {"sandbox", "result", "config.json"})

    def test_config_snapshot_preserves_overrides_without_copying_credentials(self):
        auth_file = Path(self.temporary.name) / "auth.json"
        secret = "test-credential-must-not-be-saved"
        auth_file.write_text(json.dumps({"OPENAI_API_KEY": secret}))
        config = RunConfig(
            suite="suite01-easy-1", layout="layout01", style="style01", model="custom-model",
            output=Path(self.temporary.name) / "configured", reasoning_effort="low",
            auth_file=auth_file, trial_seeds=(2, 3), score_seeds=(4, 5),
            episode_seconds=0.1, wall_seconds=42, max_trials=7, controller_timeout=8,
            robot_kind="franka", video_fps=10, score_workers=2, token_prices=(1.5, 0.2, 3.0),
        )
        with Sandbox(config.sandbox_dir) as sandbox:
            TaskSuite(config, sandbox)
        text = (config.output / "config.json").read_text()
        self.assertNotIn(secret, text)
        self.assertEqual(json.loads(text), {
            "suite": "suite01-easy-1", "layout": "layout01", "style": "style01",
            "model": "custom-model", "output": str(config.output), "reasoning_effort": "low",
            "auth_file": str(auth_file), "trial_seeds": [2, 3], "score_seeds": [4, 5],
            "episode_seconds": 0.1, "wall_seconds": 42, "max_trials": 7,
            "controller_timeout": 8, "robot_kind": "franka", "video_fps": 10,
            "score_workers": 2, "token_prices": [1.5, 0.2, 3.0], "input_type": "ground_truth",
            "controller_api": "motion",
        })

    def test_measurements_are_nullable_but_control_protocol_stays_strict(self):
        value = {"scalar": np.array(np.inf), "values": np.array([1.0, np.nan]), "time_sec": 1.0}
        self.assertEqual(self.suite.metrics(value), {"scalar": None, "values": [1.0, None]})
        self.assertEqual(json_measurements(np.float64(-np.inf)), None)
        with self.assertRaises(ValueError):
            send(io.BytesIO(), {"action": np.array([np.nan])})

    def test_simulation_progress_tracks_physical_steps_and_one_terminal_result(self):
        events = []
        service = SimulationService(self.config, self.suite.sandbox, self.suite,
                                    on_progress=lambda event, data: events.append((event, data)))
        episode = SimulationEpisode(service)
        self.addCleanup(episode.release, "test_cleanup")
        env = _Environment()
        env.runtime = SimpleNamespace(contacts=lambda: [])
        with (
            patch.object(self.suite, "make_environment", return_value=env),
            patch.object(self.suite, "controller_context", return_value={}),
        ):
            episode.reset({"task": "open_door", "robots": {
                "robot_1.yaml": (EXAMPLES / "robot_1.yaml").read_text(),
            }, "mount": (EXAMPLES / "mount.yaml").read_text()})
            for _ in range(3):
                episode.step({"action": {"robot": [0.0]}})
            episode.release("closed_early")
        self.assertEqual([kind for kind, _ in events], [
            "trial_started", "trial_ready", "trial_step", "trial_step", "trial_step", "trial_finished",
        ])
        self.assertEqual(events[-1][1]["steps"], 3)
        self.assertEqual(events[-1][1]["reward"], 4.5)
        self.assertEqual(events[-1][1]["stop_reason"], "truncated")
        self.assertTrue(env.closed)

    def test_invalid_candidate_retains_all_rows_without_publishing_partial_files(self):
        design = self.candidate()
        (design / "controllers/open_door.py").unlink()
        report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "invalid_submission")
        self.assertEqual(report["trial_count"], 0)
        self.assertEqual(len(report["episodes"]), 4)
        self.assertTrue(all(row["stop_reason"] == "invalid_submission" for row in report["episodes"]))
        self.assertTrue(all(row["score"] is None and not row["outcome_valid"] for row in report["episodes"]))
        self.assertEqual({path.name for path in self.config.result_dir.iterdir()}, {"report.json", "results.log"})

    def test_report_counts_failed_and_unfinished_design_resets_without_scoring_episodes(self):
        self.candidate()
        service = SimulationService(self.config, self.suite.sandbox, self.suite)
        episode = SimulationEpisode(service)
        self.addCleanup(episode.release, "test_cleanup")
        request = {"task": "open_door", "robots": {
            "robot_1.yaml": (EXAMPLES / "robot_1.yaml").read_text(),
        }, "mount": (EXAMPLES / "mount.yaml").read_text()}
        with (
            patch.object(self.suite, "make_environment", side_effect=[_Environment(), RuntimeError("setup failed")]),
            patch.object(self.suite, "controller_context", return_value={}),
        ):
            episode.reset(request)
            episode.release("closed_early")
            with self.assertRaisesRegex(RuntimeError, "setup failed"):
                episode.reset(request)
        trials = self.config.sandbox_dir / "private/trials"
        # A process can stop after accepting a reset and before saving its result.
        pending = trials / "0003"
        pending.mkdir()
        (pending / "request.json").write_text(json.dumps({"trial": 3, "task": "open_door"}))
        (trials / "0004").mkdir()
        (trials / "notes").mkdir()
        (trials / "notes/request.json").write_text("{}")
        with self.simulation():
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed")
        self.assertEqual(len(report["episodes"]), 4)
        self.assertEqual(report["trial_count"], 3)
        saved = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(saved["trial_count"], 3)
        self.assertIn("Trial resets: 3\n", (self.config.result_dir / "results.log").read_text())

    def test_interrupted_design_writes_report_without_freezing_or_running_episodes(self):
        self.candidate()
        report = self.evaluator.finalize({"stop_reason": "interrupted"}, interrupted=True)
        self.assertEqual(report["status"], "interrupted")
        self.assertEqual(report["submission_hashes"], {})
        self.assertTrue(all(row["stop_reason"] == "interrupted" for row in report["episodes"]))
        self.assertFalse((self.config.result_dir / "robot_1.yaml").exists())

    def test_unsuccessful_rollouts_complete_and_freeze_independent_copies(self):
        design = self.candidate()
        (design / "scratch.txt").write_text("not part of the submission")
        with self.simulation() as (environments, controllers):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed")
        self.assertEqual(len(environments), 4)
        self.assertTrue(all(env.closed for env in environments))
        self.assertTrue(all(controller.closed for controller in controllers))
        for row in report["episodes"]:
            self.assertFalse(row["success"])
            self.assertTrue(row["outcome_valid"])
            self.assertEqual(row["score"], 0.0)
            self.assertEqual(row["reward"], 4.5)
            self.assertEqual(row["metrics"]["progress"], 1.0)
            self.assertEqual(row["video_frames"], 3)
        frozen = self.config.result_dir / "controllers/open_door.py"
        content = frozen.read_bytes()
        (design / "controllers/open_door.py").write_text("changed source")
        self.assertEqual(frozen.read_bytes(), content)
        self.assertFalse((self.config.result_dir / "scratch.txt").exists())
        self.assertEqual(frozen.stat().st_mode & 0o222, 0)
        saved = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(saved["submission_hashes"], report["submission_hashes"])

    def test_video_sampling_reduces_capture_work_and_preserves_final_state_and_scores(self):
        for fps, ticks in ((1, [0, 3]), (10, [0, 3]), (25, [0, 2, 3]), (50, [0, 1, 2, 3])):
            with self.subTest(fps=fps):
                self.config = RunConfig(
                    suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                    output=Path(self.temporary.name) / f"fps{fps}", episode_seconds=0.06,
                    score_seeds=(100,), video_fps=fps, score_workers=1,
                )
                with Sandbox(self.config.sandbox_dir) as sandbox:
                    self.suite = TaskSuite(self.config, sandbox)
                self.evaluator = Evaluator(self.config, self.suite)
                self.candidate()
                rendered = []

                def capture(env, camera):
                    rendered.append((env.steps, camera))
                    return np.zeros((8, 8, 3), dtype=np.uint8)

                with self.simulation(), patch.object(_Environment, "camera_frame", capture):
                    report = self.evaluator.finalize(SESSION)
                self.assertEqual(report["status"], "completed")
                self.assertEqual(rendered, [
                    (tick, camera) for tick in ticks for camera in self.suite.cameras
                ] * len(self.suite.tasks))
                self.assertEqual(report["video_fps"], fps)
                for row in report["episodes"]:
                    self.assertEqual(row["video_frames"], len(ticks))
                    self.assertEqual(row["steps"], 3)
                    self.assertEqual(row["reward"], 4.5)
                    self.assertEqual(row["stop_reason"], "truncated")
                    timings = row["timing_seconds"]
                    self.assertGreater(timings["total"], 0)
                    self.assertGreaterEqual(timings["total"], sum(
                        seconds for phase, seconds in timings.items() if phase != "total"
                    ))

    def test_videos_combine_all_cameras_in_layout_order_at_the_same_step(self):
        from imageio.v2 import get_reader, get_writer

        cameras = ("side", "main", "top")
        sizes = ((16, 16), (12, 20), (8, 24))
        for count in (1, 2, 3):
            with self.subTest(cameras=count):
                self.config = RunConfig(
                    suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                    output=Path(self.temporary.name) / f"cameras{count}", episode_seconds=0.06,
                    score_seeds=(100,), score_workers=1,
                )
                with Sandbox(self.config.sandbox_dir) as sandbox:
                    self.suite = TaskSuite(self.config, sandbox)
                self.suite.cameras = cameras[:count]
                self.suite.main_camera = "main" if count > 1 else "side"
                self.evaluator = Evaluator(self.config, self.suite)
                self.candidate()

                def capture(env, camera):
                    index = cameras.index(camera)
                    return np.full((*sizes[index], 3), 40 * (index + 1) + env.steps, dtype=np.uint8)

                with (
                    self.simulation(), patch.object(_Environment, "camera_frame", capture),
                    patch("codesign.coding.evaluation.evaluator.imageio.get_writer", get_writer),
                    patch("codesign.coding.evaluation.evaluator.imageio.get_reader", get_reader),
                ):
                    report = self.evaluator.finalize(SESSION)
                self.assertEqual(report["status"], "completed")
                for row in report["episodes"]:
                    self.assertEqual(row["video_frames"], 3)
                    self.assertTrue(row["video_decodes"])
                    with get_reader(self.config.result_dir / row["video"]) as reader:
                        for index, tick in enumerate((0, 2, 3)):
                            frame = reader.get_data(index)
                            self.assertEqual(frame.shape, (16, sum(width for _, width in sizes[:count]), 3))
                            left = 0
                            for camera, (height, width) in enumerate(sizes[:count]):
                                top = (16 - height) // 2
                                np.testing.assert_allclose(
                                    frame[top:top + height, left:left + width],
                                    40 * (camera + 1) + tick, atol=4,
                                )
                                if top:
                                    self.assertLessEqual(frame[:top, left:left + width].max(), 4)
                                    self.assertLessEqual(frame[top + height:, left:left + width].max(), 4)
                                left += width

    def test_video_rate_validation_and_cli(self):
        arguments = ["--suite", "suite01-easy-1", "--layout", "layout01", "--style", "style01",
                     "--model", "unused", "--output", str(Path(self.temporary.name) / "cli")]
        self.assertEqual(parse_args(arguments).video_fps, 25)
        self.assertEqual(parse_args(arguments + ["--video-fps", "10"]).video_fps, 10)
        self.assertEqual(parse_args(arguments).score_workers, 16)
        self.assertEqual(parse_args(arguments + ["--score-workers", "2"]).score_workers, 2)
        for fps in (0, -1, 24, 100, 25.0, True):
            with self.subTest(fps=fps), self.assertRaisesRegex(ValueError, "--video-fps"):
                RunConfig(suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                          output=Path(self.temporary.name) / "invalid", video_fps=fps)
        for workers in (0, -1, 2.0, True):
            with self.subTest(workers=workers), self.assertRaisesRegex(ValueError, "--score-workers"):
                RunConfig(suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                          output=Path(self.temporary.name) / "invalid", score_workers=workers)

    def test_controller_error_keeps_the_last_state_between_recording_ticks(self):
        self.candidate()
        rendered = []

        def capture(env, camera):
            rendered.append(env.steps)
            return np.zeros((8, 8, 3), dtype=np.uint8)

        def control(controller, obs):
            if np.any(obs["joint_effort"]):
                raise RuntimeError("controller failed")
            return {"robot": np.zeros(1)}

        with (
            self.simulation(), patch.object(_Controller, "control", control),
            patch.object(_Environment, "camera_frame", capture),
        ):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        self.assertEqual(rendered, [
            tick for tick in (0, 1) for _ in self.suite.cameras
        ] * 4)
        for row in report["episodes"]:
            self.assertEqual(row["stop_reason"], "controller_error")
            self.assertEqual(row["steps"], 1)
            self.assertEqual(row["reward"], 1.5)
            self.assertEqual(row["score"], 0.0)
            self.assertTrue(row["outcome_valid"])
            self.assertFalse(row["success"])
            self.assertTrue(row["failure"])
            self.assertEqual(row["video_frames"], 2)
            self.assertGreater(row["timing_seconds"]["controller"], 0)

    def test_controller_error_before_first_step_is_a_valid_zero_score_failure(self):
        self.candidate()
        with self.simulation(), patch.object(
            _Controller, "control", side_effect=RuntimeError("controller initialization failed"),
        ):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        for row in report["episodes"]:
            self.assertEqual(row["stop_reason"], "controller_error")
            self.assertEqual(row["steps"], 0)
            self.assertEqual(row["reward"], 0.0)
            self.assertFalse(row["completed"])
            self.assertTrue(row["outcome_valid"])
            self.assertEqual(row["score"], 0.0)
            self.assertFalse(row["success"])
            self.assertTrue(row["failure"])
            self.assertEqual(row["error"], "RuntimeError: controller initialization failed")

    def test_progress_tracks_each_scored_episode_and_completed_step(self):
        self.candidate()
        events = []
        self.evaluator.on_progress = lambda event, data: events.append((event, data))
        with self.simulation():
            report = self.evaluator.finalize(SESSION)
        starts = [data for event, data in events if event == "score_started"]
        steps = [data for event, data in events if event == "score_step"]
        finishes = [data for event, data in events if event == "score_finished"]
        self.assertEqual(len(starts), 4)
        self.assertEqual(len(steps), 12)
        self.assertTrue(all(data["total"] == 4 for data in starts))
        self.assertEqual(finishes, report["episodes"])
        self.assertEqual(steps[-1]["reward"], 4.5)
        self.assertEqual(steps[-1]["simulated_seconds"], .06)

    def test_environment_errors_keep_partial_measurements_and_continue(self):
        self.candidate()
        with self.simulation(RuntimeError("physics failed")) as (environments, controllers):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        self.assertEqual(len(environments), 4)
        self.assertTrue(all(env.closed for env in environments))
        self.assertTrue(all(controller.closed for controller in controllers))
        for row in report["episodes"]:
            self.assertEqual(row["stop_reason"], "environment_error")
            self.assertEqual(row["steps"], 1)
            self.assertEqual(row["reward"], 1.5)
            self.assertEqual(row["peak_joint_effort"], 2.0)
            self.assertTrue(row["measurements_partial"])
            self.assertFalse(row["outcome_valid"])
            self.assertIsNone(row["score"])

    def test_interrupted_rollout_retains_partial_row_and_marks_pending_rows(self):
        self.candidate()
        with self.simulation(KeyboardInterrupt()) as (environments, controllers):
            with self.assertRaises(KeyboardInterrupt):
                self.evaluator.finalize(SESSION)
        self.assertTrue(environments[0].closed)
        self.assertTrue(controllers[0].closed)
        report = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(report["status"], "interrupted")
        self.assertEqual(report["episodes"][0]["reward"], 1.5)
        self.assertTrue(report["episodes"][0]["measurements_partial"])
        self.assertTrue(all(row["stop_reason"] == "interrupted" for row in report["episodes"]))

    def test_video_errors_preserve_physical_results(self):
        self.candidate()
        with self.simulation(video_failure=True):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        self.assertTrue(all(row["completed"] and row["reward"] == 4.5 for row in report["episodes"]))
        self.assertTrue(all("video_error" in row for row in report["episodes"]))

    def test_secondary_camera_errors_preserve_physical_results(self):
        self.candidate()

        def capture(env, camera):
            if camera == self.suite.cameras[-1]:
                raise RuntimeError("secondary camera failed")
            return np.zeros((8, 8, 3), dtype=np.uint8)

        with self.simulation(), patch.object(_Environment, "camera_frame", capture):
            report = self.evaluator.finalize(SESSION)
        self.assertEqual(report["status"], "completed_with_errors")
        for row in report["episodes"]:
            self.assertTrue(row["completed"])
            self.assertEqual(row["reward"], 4.5)
            self.assertEqual(row["video_frames"], 0)
            self.assertIn("secondary camera failed", row["video_error"])

    def test_incomplete_token_capture_retains_observed_counts(self):
        events = [{"type": "turn.completed", "usage": {"input_tokens": 10, "output_tokens": 2}}]
        (self.config.sandbox_dir / "private/codex.jsonl").write_text(
            "\n".join(json.dumps(event) for event in events) + "\n"
        )
        report = self.evaluator.finalize({"exit_code": None, "stop_reason": "wall_timeout"}, interrupted=True)
        usage = report["token_usage"]
        self.assertFalse(usage["coverage_complete"])
        self.assertIsNone(usage["total_tokens"])
        self.assertEqual(usage["observed_completed_turns"]["input_tokens"], 10)

    def test_completed_turn_costs_are_written_to_json_and_readable_report(self):
        self.config = RunConfig(
            suite="suite01-easy-1", layout="layout01", style="style01", model="custom-provider-model",
            output=Path(self.temporary.name) / "priced", episode_seconds=0.06,
            score_seeds=(100, 101), score_workers=1, token_prices=(2, 0.1, 10),
        )
        with Sandbox(self.config.sandbox_dir) as sandbox:
            self.suite = TaskSuite(self.config, sandbox)
        self.evaluator = Evaluator(self.config, self.suite)
        events = [
            {"type": "turn.completed", "usage": {
                "input_tokens": 600_000, "cached_input_tokens": 500_000, "output_tokens": 40_000,
            }},
            {"type": "turn.completed", "usage": {
                "input_tokens": 400_000, "cached_input_tokens": 300_000, "output_tokens": 60_000,
            }},
        ]
        (self.config.sandbox_dir / "private/codex.jsonl").write_text(
            "\n".join(json.dumps(event) for event in events) + "\n"
        )
        self.candidate()
        with self.simulation():
            report = self.evaluator.finalize({"exit_code": 0, "stop_reason": "completed"})
        self.assertEqual(report["token_cost"]["cost_usd"]["total"], 1.48)
        saved = json.loads((self.config.result_dir / "report.json").read_text())
        self.assertEqual(saved["token_cost"], report["token_cost"])
        log = (self.config.result_dir / "results.log").read_text()
        self.assertIn('Token cost: ', log)
        self.assertIn('"total": 1.48', log)


class CodingLifecycleTests(unittest.TestCase):
    def test_config_snapshot_survives_partial_setup_failure(self):
        with tempfile.TemporaryDirectory() as temporary:
            config = RunConfig(
                suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                output=Path(temporary) / "run",
            )
            with patch.object(TaskSuite, "_copy_inputs", side_effect=OSError("export failed")):
                with self.assertRaisesRegex(OSError, "export failed"), Sandbox(config.sandbox_dir) as sandbox:
                    TaskSuite(config, sandbox)
            saved = json.loads((config.output / "config.json").read_text())
            self.assertEqual(saved["episode_seconds"], 30.0)
            self.assertEqual(saved["max_trials"], 100)
            self.assertFalse((config.sandbox_dir / "agent-state").exists())

    def test_finalize_runs_once_after_teardown_on_normal_error_and_interrupt_paths(self):
        for failure in (None, RuntimeError("agent failed"), KeyboardInterrupt()):
            with self.subTest(failure=type(failure).__name__), tempfile.TemporaryDirectory() as temporary:
                config = RunConfig(
                    suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                    output=Path(temporary) / "run",
                )
                events = []
                sandbox, service, gateway = MagicMock(), MagicMock(), MagicMock()
                sandbox.__enter__.return_value = sandbox
                sandbox.__exit__.side_effect = lambda *args: events.append("sandbox_closed")
                service.__exit__.side_effect = lambda *args: events.append("service_closed")
                gateway.__exit__.side_effect = lambda *args: events.append("gateway_closed")
                auth = SimpleNamespace(provider="test", destinations=set())

                def finalize(session, *, interrupted):
                    self.assertEqual(events, ["gateway_closed", "service_closed", "sandbox_closed"])
                    self.assertEqual(interrupted, isinstance(failure, KeyboardInterrupt))
                    if isinstance(failure, RuntimeError):
                        self.assertEqual(session["launcher_error"], "RuntimeError")
                    return {"status": "completed"}

                with ExitStack() as stack:
                    stack.enter_context(patch("codesign.coding.sandbox.Sandbox", return_value=sandbox))
                    stack.enter_context(patch("codesign.coding.task_suite.TaskSuite"))
                    stack.enter_context(patch("codesign.coding.agent.auth.prepare_auth", return_value=auth))
                    stack.enter_context(patch("codesign.coding.agent.session.launch_session", side_effect=failure))
                    stack.enter_context(patch("codesign.coding.services.simulation.SimulationService", return_value=service))
                    stack.enter_context(patch("codesign.coding.services.inference.InferenceGateway", return_value=gateway))
                    evaluator = stack.enter_context(patch("codesign.coding.evaluation.Evaluator"))
                    evaluator.return_value.finalize.side_effect = finalize
                    if failure is None:
                        run(config)
                    else:
                        with self.assertRaises(type(failure)) as raised:
                            run(config)
                        self.assertIs(raised.exception, failure)
                    evaluator.return_value.finalize.assert_called_once()

    def test_secondary_finalization_failure_does_not_replace_launcher_error(self):
        with tempfile.TemporaryDirectory() as temporary, ExitStack() as stack:
            config = RunConfig(
                suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                output=Path(temporary) / "run",
            )
            stack.enter_context(patch("codesign.coding.sandbox.Sandbox"))
            stack.enter_context(patch("codesign.coding.task_suite.TaskSuite"))
            original = RuntimeError("setup failed")
            stack.enter_context(patch("codesign.coding.agent.auth.prepare_auth", side_effect=original))
            evaluator = stack.enter_context(patch("codesign.coding.evaluation.Evaluator"))
            evaluator.return_value.finalize.side_effect = OSError("disk full")
            with self.assertRaises(RuntimeError) as raised:
                run(config)
            self.assertIs(raised.exception, original)
            self.assertIn("disk full", original.__notes__[0])


if __name__ == "__main__":
    unittest.main()
