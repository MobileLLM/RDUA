"""Exercise the generic entrypoint with real MuJoCo and model transport doubles."""

import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import numpy as np
import yaml

from controller.agents.prompts import ACTOR_PROMPT, PLANNER_PROMPT
from evaluation.runner import build_parser, main
from tests.support.agents import metadata, observation


class EvaluationTestCase(unittest.TestCase):
    def evaluate(self, environment, flags):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "environment.yaml"
            path.write_text(yaml.safe_dump({"benchmark": "byorobotsim", **environment}))
            return main(
                [
                    "--eval-config",
                    str(path),
                    "--model",
                    "test",
                    "--log-dir",
                    str(Path(directory) / "logs"),
                    *flags,
                ]
            )


class EvaluationArgumentsTests(EvaluationTestCase):
    def test_wall_time_limit_defaults_and_batch_forwarding(self):
        from evaluation.eval_byorobotsim import build_parser as batch_parser
        from evaluation.eval_byorobotsim import runtime_flags

        args = build_parser().parse_args(["--eval-config", "unused.yaml"])
        self.assertEqual(args.wall_time_limit, 300)
        args = batch_parser().parse_args(["--wall-time-limit", "600"])
        flags = runtime_flags(args)
        self.assertEqual(flags[flags.index("--wall-time-limit") + 1], "600.0")

    def test_wall_time_limit_rejects_invalid_values_before_environment_setup(self):
        for value in ("0", "-1", "nan", "inf"):
            with (
                self.subTest(value=value),
                patch("evaluation.runner.RemoteEnvironment") as environment,
            ):
                with self.assertRaises(SystemExit):
                    self.evaluate(
                        {"task_suite": "robosuite", "task": "cube_stack"},
                        ["--wall-time-limit", value],
                    )
                environment.assert_not_called()

    def test_motion_failure_limit_rejects_zero_before_environment_setup(self):
        with patch("evaluation.runner.RemoteEnvironment") as environment:
            with self.assertRaises(SystemExit):
                self.evaluate(
                    {"task_suite": "robosuite", "task": "cube_stack"},
                    ["--max-consecutive-motion-failures", "0"],
                )
            environment.assert_not_called()

    def test_manipulation_modes_are_mutually_exclusive(self):
        with self.assertRaises(SystemExit) as error:
            self.evaluate(
                {"task_suite": "robosuite", "task": "cube_stack"},
                ["--joint-tools-only", "--manipulation-config", "tools.json"],
            )
        self.assertEqual(error.exception.code, 2)

    def test_rejects_task_outside_selected_suite_before_constructing_environment(self):
        with self.assertRaises(SystemExit) as error:
            self.evaluate(
                {"task_suite": "robosuite", "task": "open_door"}, ["--no-viewer"]
            )
        self.assertEqual(error.exception.code, 2)

    def test_rejects_invalid_timestep(self):
        for timestep in ("nan", "0", "0.03"):
            with self.subTest(timestep=timestep), self.assertRaises(SystemExit):
                self.evaluate(
                    {
                        "task_suite": "robosuite",
                        "task": "cube_stack",
                        "physics_timestep": float(timestep),
                    },
                    ["--no-viewer"],
                )


class EvaluationReportTests(EvaluationTestCase):
    def test_wall_time_limit_interrupts_model_and_saves_report(self):
        requests = []
        environment = MagicMock()
        environment.__enter__.return_value = environment
        environment.context = {
            **metadata(100),
            "task_id": "cube_stack",
            "task_suite": "robosuite",
            "benchmark": {"name": "byorobotsim"},
        }
        environment.initial_observation = observation()
        environment.initial_info = {}
        environment.robot_description = None
        environment.obstacles = []
        environment.resolved_config = {}

        def complete(client, instructions, payload, image_groups, *, tools=()):
            # A blocked request must stop before the per-request timeout.
            requests.append(client.role)
            time.sleep(2)
            raise AssertionError("Episode deadline did not interrupt the model")

        with (
            tempfile.TemporaryDirectory() as directory,
            patch.dict("os.environ", {"OPENAI_API_KEY": "test-only"}),
            patch("evaluation.runner.RemoteEnvironment", return_value=environment),
            patch("evaluation.logger.recording.imageio.get_writer"),
            patch("controller.agents.client.OpenAIAgentClient.complete", complete),
        ):
            report = self.evaluate(
                {"task_suite": "robosuite", "task": "cube_stack", "steps": 100},
                [
                    "--no-viewer",
                    "--joint-tools-only",
                    "--log-dir",
                    directory,
                    "--wall-time-limit",
                    "0.2",
                ],
            )
            self.assertEqual(requests, ["planner"])
            self.assertEqual(report["reason"], "wall_time_limit")
            self.assertFalse(report["success"])
            self.assertEqual(report["controller_status"], "budget_exhausted")
            self.assertEqual(report["steps"], 0)
            self.assertLess(report["wall_seconds"], 1)
            log_dir = Path(report["log_dir"])
            self.assertEqual(json.loads((log_dir / "report.json").read_text()), report)
            self.assertTrue((log_dir / "recording.json").is_file())
            events = [
                json.loads(line)
                for line in (log_dir / "events.jsonl").read_text().splitlines()
            ]
            self.assertEqual(events[-1]["reason"], "wall_time_limit")
            self.assertTrue(events[-1]["truncated"])
            self.assertFalse(any(event["event"] == "runner_error" for event in events))
            environment.step.assert_not_called()


class EvaluationRunnerIntegrationTests(EvaluationTestCase):
    def test_motion_failure_limit_saves_report_without_consuming_step_budget(self):
        from controller.tools import (
            PerceptionExecution,
            ToolDefinition,
            ToolRegistry,
            ToolResult,
        )

        registry = ToolRegistry(
            [
                ToolDefinition(
                    "move_to",
                    "Move",
                    {"type": "object"},
                    lambda args, context: PerceptionExecution(
                        lambda obs: ToolResult("error", error="No valid trajectory")
                    ),
                )
            ]
        )

        def complete(client, instructions, payload, image_groups, *, tools=()):
            if client.role == "planner":
                return {
                    "subgoals": [
                        {
                            "id": "pick",
                            "detail": "Pick",
                            "success_criteria": "Cube lifted",
                        }
                    ]
                }
            return {"action": "tool", "tool": "move_to", "args": {}}

        with (
            tempfile.TemporaryDirectory() as directory,
            patch.dict("os.environ", {"OPENAI_API_KEY": "test-only"}),
            patch("controller.agents.client.OpenAIAgentClient.complete", complete),
            patch("controller.tools.ToolRegistry", return_value=registry),
        ):
            report = self.evaluate(
                {"task_suite": "robosuite", "task": "cube_stack", "steps": 100},
                [
                    "--no-viewer",
                    "--joint-tools-only",
                    "--log-dir",
                    directory,
                    "--max-consecutive-motion-failures",
                    "3",
                ],
            )
            self.assertEqual(report["controller_status"], "failed")
            self.assertEqual(report["steps"], 0)
            self.assertEqual(report["tool_calls"], {"move_to": 3})
            self.assertEqual(
                json.loads((Path(report["log_dir"]) / "report.json").read_text()),
                report,
            )

    def test_real_tasks_use_native_instructions_and_only_standard_prompts(self):
        for suite, task, configured in (
            ("robosuite", "cube_stack", False),
            ("robosuite", "cube_stack", True),
            ("workstation_assistant", "put_purple_cube_from_desk_to_drawer2", False),
        ):
            with (
                self.subTest(task=task, configured=configured),
                tempfile.TemporaryDirectory() as directory,
            ):
                calls = []

                def complete(client, instructions, payload, image_groups, *, tools=()):
                    calls.append((client.role, instructions, json.loads(payload)))
                    self.assertTrue(image_groups)
                    self.assertTrue(all(images for _, images in image_groups))
                    if client.role == "planner":
                        return {
                            "subgoals": [
                                {
                                    "id": "observe",
                                    "detail": "Observe the scene",
                                    "success_criteria": "Scene observed",
                                }
                            ]
                        }
                    self.assertEqual(
                        [label for label, _ in image_groups],
                        ["subgoal_start", "current"] if configured else ["current"],
                    )
                    return {
                        "action": "tool",
                        "tool": "command_joints",
                        "args": {"joint_deltas": {}, "grippers": {}, "steps": 1},
                    }

                environment = {"task_suite": suite, "task": task, "steps": 2}
                flags = []
                if suite == "workstation_assistant":
                    root = (
                        Path(__file__).resolve().parents[1]
                        / "evaluation/configs/robot_config/workstation_desk"
                    )
                    environment.update(
                        robot=str(root / "L01_robot_piper.yaml"),
                        mount=str(root / "L01_mount_piper.yaml"),
                        layout="layout01",
                        style="style01",
                    )
                if configured:
                    config = Path(directory) / "tools.json"
                    identity = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
                    config.write_text(
                        json.dumps(
                            {
                                "kinematics_id": "test",
                                "gripper_id": "gloria_m",
                                "joint_map": {"joint": "joint"},
                                "world_from_base": identity,
                                "tool_from_grasp": identity,
                            }
                        )
                    )
                    environment["cameras"] = ["table_overview"]
                    flags += [
                        "--manipulation-config",
                        str(config),
                        "--actor-send-subgoal-start-images",
                    ]
                if not configured:
                    flags += ["--joint-tools-only"]
                with (
                    patch.dict("os.environ", {"OPENAI_API_KEY": "test-only"}),
                    patch(
                        "controller.agents.client.OpenAIAgentClient.complete", complete
                    ),
                ):
                    report = self.evaluate(
                        environment, ["--no-viewer", "--log-dir", directory, *flags]
                    )
                self.assertEqual(report["steps"], 2)
                self.assertFalse(report["success"])
                self.assertEqual(
                    json.loads((Path(report["log_dir"]) / "report.json").read_text()),
                    report,
                )
                self.assertEqual(calls[0][1], PLANNER_PROMPT)
                self.assertTrue(calls[0][2]["instruction"])
                for role, instructions, payload in calls[1:]:
                    self.assertEqual(role, "actor")
                    self.assertEqual(instructions, ACTOR_PROMPT)
                    self.assertEqual(payload["instruction"], calls[0][2]["instruction"])
                    expected = {"inspect_joints", "command_joints"}
                    if configured:
                        expected |= {"python", "perceive", "grasp", "move_to"}
                    self.assertEqual(
                        {tool["name"] for tool in payload["available_tools"]}, expected
                    )

    def test_automatic_setup_reuses_cache_and_creates_fresh_sessions(self):
        from manipulation_tools.contracts import Register, SceneRequest

        root = Path(__file__).resolve().parents[1]
        gripper = (
            root
            / "manipulation_tools/assets/grippers/gloria_m/registration.reference.json"
        )
        client = Mock()
        client.register.side_effect = lambda **spec: (
            Register.model_validate(spec) and {"kinematics_id": "registered"}
        )
        client.scene.side_effect = lambda **spec: (
            SceneRequest.model_validate(spec)
            and {"scene_id": "scene-" + spec["session_id"]}
        )
        seen_tools = []

        def complete(agent, instructions, payload, image_groups, *, tools=()):
            payload = json.loads(payload)
            if agent.role == "planner":
                return {
                    "subgoals": [
                        {
                            "id": "observe",
                            "detail": "Observe",
                            "success_criteria": "Scene observed",
                        }
                    ]
                }
            seen_tools.append({tool["name"] for tool in payload["available_tools"]})
            return {
                "action": "tool",
                "tool": "command_joints",
                "args": {"joint_deltas": {}, "grippers": {}, "steps": 1},
            }

        with (
            tempfile.TemporaryDirectory() as cache,
            patch.dict("os.environ", {"OPENAI_API_KEY": "test-only"}),
            patch("controller.agents.client.OpenAIAgentClient.complete", complete),
            patch(
                "controller.tools.manipulation.preparation.GLORIA_REGISTRATION", gripper
            ),
            patch("controller.tools.manipulation.setup.Client", return_value=client),
        ):
            environment = {"task_suite": "robosuite", "task": "cube_stack", "steps": 1}
            cube_args = [
                "--no-viewer",
                "--cache-dir",
                cache,
                "--manipulation-url",
                "http://localhost:9999",
            ]
            self.evaluate(environment, cube_args)
            cached = {
                p: p.stat().st_mtime_ns for p in Path(cache).glob("robots/*/robot.urdf")
            }
            self.assertTrue(cached)
            first_spec = client.register.call_args.kwargs
            first_scene = client.scene.call_args.kwargs
            self.assertTrue(
                any(
                    item["name"].startswith("table_top_")
                    for item in first_scene["obstacles"]
                )
            )
            viewer = MagicMock()
            viewer.__enter__.return_value = viewer
            viewer.url = "http://localhost:test"
            with patch(
                "controller.viewer.server.ControllerViewer", return_value=viewer
            ):
                self.evaluate(
                    environment, [arg for arg in cube_args if arg != "--no-viewer"]
                )
            viewer.__exit__.assert_called_once()
            viewer.configure_obstacles.assert_called_once_with(
                client.scene.call_args.kwargs["obstacles"]
            )
            viewer.configure_robot.assert_called_once()
            self.assertEqual(
                cached,
                {
                    p: p.stat().st_mtime_ns
                    for p in Path(cache).glob("robots/*/robot.urdf")
                },
            )
            self.assertEqual(first_spec, client.register.call_args.kwargs)
            self.assertNotEqual(
                first_scene["session_id"], client.scene.call_args.kwargs["session_id"]
            )
            self.assertEqual(
                len(list(Path(cache).glob("robots/*/registration.json"))), len(cached)
            )
            self.assertFalse(list(Path(cache).rglob("manipulation-config.json")))
            hardware = root / "evaluation/configs/robot_config/workstation_desk"
            self.evaluate(
                {
                    "task_suite": "workstation_assistant",
                    "task": "put_purple_cube_from_desk_to_drawer2",
                    "robot": str(hardware / "L01_robot_piper.yaml"),
                    "mount": str(hardware / "L01_mount_piper.yaml"),
                    "layout": "layout01",
                    "style": "style01",
                    "steps": 1,
                },
                ["--no-viewer", "--cache-dir", cache],
            )
            names = {
                item["name"] for item in client.scene.call_args.kwargs["obstacles"]
            }
            self.assertTrue(any(name.startswith("drawer_unit_root_") for name in names))
            self.assertFalse(
                any(name.startswith("drawer_unit_middle") for name in names)
            )
        self.assertEqual(client.wait_ready.call_count, 3)
        self.assertEqual(len(seen_tools), 3)
        for names in seen_tools:
            self.assertEqual(
                names,
                {
                    "python",
                    "perceive",
                    "grasp",
                    "move_to",
                    "inspect_joints",
                    "command_joints",
                },
            )


class ObservationAdapterTests(EvaluationTestCase):
    def test_automatic_observations_include_current_base_and_tool_pose(self):
        from controller.simulation import camera_observation

        base = SimpleNamespace(position=[1, 2, 3], quaternion=[1, 0, 0, 0])
        tool = SimpleNamespace(position=[4, 5, 6], quaternion=[1, 0, 0, 0])
        env = SimpleNamespace(
            robot=SimpleNamespace(
                root_link="base",
                joints=[],
                gripper_controls={
                    "hand": SimpleNamespace(open_targets={}, closed_targets={})
                },
                module_links={("hand", "tool0"): "tool"},
            ),
            runtime=SimpleNamespace(
                robot_link_pose=lambda name: base if name == "base" else tool
            ),
            camera_frame=lambda camera: np.zeros((2, 2, 3), dtype=np.uint8),
            _camera_frames={
                "view": SimpleNamespace(
                    rgb=np.zeros((2, 2, 3), dtype=np.uint8),
                    depth_m=np.ones((2, 2)),
                    intrinsics=np.eye(3),
                    camera_to_world=np.eye(4),
                    near_m=0.01,
                    far_m=10,
                )
            },
        )
        automatic = camera_observation(
            env, {}, camera_ids=["view"], calibrated=True, update_base=True
        )
        self.assertEqual(
            automatic["manipulation_obs"]["world_from_base"]["position"], [1, 2, 3]
        )
        self.assertEqual(
            automatic["manipulation_obs"]["world_tool_pose"]["position"], [4, 5, 6]
        )
        self.assertEqual(automatic["camera_calibration"]["view"]["resolution"], [2, 2])
        explicit = camera_observation(env, {}, camera_ids=["view"], calibrated=True)
        self.assertNotIn("world_from_base", explicit["manipulation_obs"])
        # Piper has no tool0; feedback must use the same canonical world link
        # that is registered for IK, rather than omitting tool measurements.
        env.robot.module_links = {("hand", "world"): "piper_world"}
        env.robot.voxel = SimpleNamespace(
            modules={"hand": SimpleNamespace(profile="piper_hand")}
        )
        piper = camera_observation(
            env, {}, camera_ids=["view"], calibrated=True, update_base=True
        )
        self.assertEqual(
            piper["manipulation_obs"]["world_tool_pose"]["position"], [4, 5, 6]
        )


if __name__ == "__main__":
    unittest.main()
