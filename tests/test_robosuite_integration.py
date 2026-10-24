"""Real robosuite checks; set ROBOSUITE_PYTHON to the isolated worker interpreter."""

from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

from controller.agents.prompts import PLANNER_PROMPT
from controller.tools.manipulation import RobotDescription, prepare_robot
from controller.tools.geometry import rotation
from evaluation.configs.loader import ROOT, load_config
from evaluation.bridge.remote_env import RemoteEnvironment
from evaluation.workers.robosuite import SUITE_TASKS


@contextmanager
def model_server():
    """Local Responses SSE double, shared with the actual CLI child processes."""
    requests = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            request = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            requests.append(request)
            if request["instructions"] == PLANNER_PROMPT:
                decision = {"subgoals": [{"id": "observe", "detail": "Observe the scene",
                                          "success_criteria": "Scene observed"}]}
            else:
                decision = {"action": "tool", "tool": "command_joints",
                            "args": {"joint_deltas": {}, "grippers": {}, "steps": 1}}
            response = {"id": "resp_test", "object": "response", "created_at": 0,
                        "status": "completed", "model": "test", "usage": None,
                        "output": [{"type": "message", "id": "msg_test", "role": "assistant",
                                    "status": "completed", "content": [{"type": "output_text",
                                        "text": json.dumps(decision), "annotations": []}]}]}
            event = {"type": "response.completed", "response": response}
            body = ("event: response.completed\ndata: " + json.dumps(event) + "\n\n").encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}/v1", requests
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)


def pose_matrix(value):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation(value["quaternion_wxyz"])
    matrix[:3, 3] = value["position"]
    return matrix


@unittest.skipUnless(os.environ.get("ROBOSUITE_PYTHON"), "Set ROBOSUITE_PYTHON for real simulator checks")
class RobosuiteIntegrationTests(unittest.TestCase):
    def test_all_robots_export_rgbd_and_hold_absolute_targets(self):
        from yourdfpy import URDF

        for name, native, dof in (("panda", "Panda", 7), ("ur5", "UR5e", 6), ("iiwa", "IIWA", 7)):
            with self.subTest(robot=name), RemoteEnvironment(
                    python=os.environ["ROBOSUITE_PYTHON"], adapter="evaluation.workers.robosuite:RobosuiteEnvironment",
                    options={"robot": name, "task": "Lift", "steps": 12, "image_size": 64, "settle_steps": 2}) as env:
                self.assertEqual(env.context["benchmark"]["robot"], native)
                self.assertEqual(env.context["benchmark"]["gripper"], "PandaGripper")
                self.assertTrue(env.context["description"])
                self.assertTrue(env.obstacles)
                self.assertEqual(len(env.context["joint_ids"]), dof)
                self.assertNotIn("object-state", env.initial_observation)
                spec = env.context["actions"]["robot"]
                limits = np.asarray(list(spec["joint_target_ranges"].values()))
                q = env.initial_observation["joint_position"]
                action = np.r_[2 * (q - limits[:, 0]) / (limits[:, 1] - limits[:, 0]) - 1, -1].astype(np.float32)
                for step in range(3):
                    obs, _, terminated, truncated, info = env.step({"robot": action})
                    np.testing.assert_allclose(obs["joint_position"], q, atol=0.03)
                    self.assertFalse(truncated)
                    self.assertFalse(terminated)
                    self.assertFalse(info["success"])
                target = q.copy()
                target[0] += 0.1
                action[:-1] = 2 * (target - limits[:, 0]) / (limits[:, 1] - limits[:, 0]) - 1
                for step in range(9):
                    obs, _, terminated, truncated, _ = env.step({"robot": action})
                    self.assertEqual(truncated, step == 8)
                    self.assertFalse(terminated)
                # Repeating one absolute command must converge to that target,
                # rather than integrate it as a new joint delta every step.
                np.testing.assert_allclose(obs["joint_position"], target, atol=0.03)
                self.assertGreater(obs["joint_position"][0] - q[0], 0.05)
                for camera in env.context["camera_ids"]:
                    self.assertEqual(obs["camera_rgb"][camera].shape, (64, 64, 3))
                    depth = obs["camera_depth"][camera]
                    self.assertEqual(depth.shape, (64, 64))
                    self.assertTrue(np.isfinite(depth).all())
                    self.assertTrue((depth > 0).all())
                    self.assertEqual(obs["camera_calibration"][camera]["resolution"], [64, 64])
                with tempfile.TemporaryDirectory() as cache:
                    prepared = prepare_robot(robot=RobotDescription(**env.robot_description), cache_dir=cache)
                    urdf = URDF.load(str(prepared.directory / "robot.urdf"), load_meshes=False, load_collision_meshes=False)
                    urdf.update_cfg(dict(zip(env.context["joint_ids"], obs["joint_position"])))
                    spec = prepared.registration
                    predicted = pose_matrix(prepared.world_from_base) @ urdf.get_transform(spec["tool_link"], spec["base_link"])
                    measured = pose_matrix(obs["manipulation_obs"]["world_tool_pose"])
                    np.testing.assert_allclose(predicted, measured, atol=1e-6)
            self.assertIsNotNone(env._process.poll())

    def test_automatic_manipulation_registration_for_iiwa(self):
        from evaluation.runner import main
        from manipulation_tools.contracts import Register, SceneRequest

        client = Mock()
        client.register.side_effect = lambda **spec: (Register.model_validate(spec) and {"kinematics_id": "test"})
        client.scene.side_effect = lambda **spec: (SceneRequest.model_validate(spec) and {"scene_id": "test"})
        with tempfile.TemporaryDirectory() as directory, model_server() as (url, requests):
            root = Path(directory)
            config = load_config(ROOT / "evaluation/configs/robosuite/lift.yaml")
            config.update(robot="iiwa", steps=2, image_size=64, settle_steps=2)
            path = root / "eval_config.yaml"
            path.write_text(yaml.safe_dump(config))
            with patch.dict(os.environ, OPENAI_API_KEY="test-only", OPENAI_BASE_URL=url), \
                    patch("controller.tools.manipulation.setup.Client", return_value=client):
                report = main(["--eval-config", str(path), "--model", "test", "--no-viewer",
                               "--worker-python", os.environ["ROBOSUITE_PYTHON"],
                               "--cache-dir", str(root / "cache"), "--log-dir", str(root / "logs")])
            self.assertEqual(report["steps"], 2)
            self.assertEqual(report["benchmark"]["robot"], "IIWA")
            self.assertEqual(client.register.call_args.kwargs["gripper_id"], "franka_panda")
            self.assertEqual(len(client.register.call_args.kwargs["active_joints"]), 7)
            self.assertTrue(client.scene.call_args.kwargs["obstacles"])
            self.assertEqual(len(requests), 3)

    def test_single_yaml_and_suite_cli_with_real_workers(self):
        with tempfile.TemporaryDirectory() as directory, model_server() as (url, requests):
            root = Path(directory)
            config = load_config(ROOT / "evaluation/configs/robosuite/lift.yaml")
            config.update(steps=2, image_size=64, settle_steps=2)
            config_path = root / "eval_config.yaml"
            config_path.write_text(yaml.safe_dump(config))
            environment = dict(os.environ, OPENAI_API_KEY="test-only", OPENAI_BASE_URL=url)
            worker_python = Path(os.environ["ROBOSUITE_PYTHON"]).absolute()
            worker_flags = ([] if worker_python == ROOT / "benchmark/.venv-robosuite/bin/python"
                            else ["--worker-python", str(worker_python)])
            common = ["--eval-config", str(config_path), "--model", "test", "--no-viewer",
                      "--joint-tools-only", *worker_flags,
                      "--log-dir", str(root / "logs")]
            commands = ([sys.executable, "-m", "evaluation", *common],
                        [sys.executable, "evaluation/eval_robosuite.py", *common,
                         "--robot", "ur5", "--num-workers", "2"])
            for command in commands:
                process = subprocess.run(command, cwd=ROOT, env=environment, capture_output=True, text=True, timeout=240)
                self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
            reports = list((root / "logs").rglob("report.json"))
            self.assertEqual(len(reports), 1 + len(SUITE_TASKS))
            for path in reports:
                report = json.loads(path.read_text())
                self.assertEqual(report["steps"], 2)
                self.assertFalse(report["success"])
                self.assertEqual(report["benchmark"]["name"], "robosuite")
                self.assertFalse(report["recording_errors"])
                self.assertEqual(report["model_calls"], {"planner": 1, "actor": 2})
            results = json.loads(next((root / "logs").rglob("results.json")).read_text())
            self.assertEqual([item["task"] for item in results], list(SUITE_TASKS))
            self.assertTrue(all(item["robot"] == "UR5e" and "error" not in item for item in results))
            self.assertEqual(len(requests), 3 * len(reports))
            self.assertTrue(all(any(item["type"] == "input_image" for item in request["input"][0]["content"])
                                for request in requests))


if __name__ == "__main__":
    unittest.main()
