"""Contract tests for worker lifecycle, wire failures, and portable configs."""

import json
import yaml
from pathlib import Path
import socket
import struct
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

import numpy as np

from evaluation.bridge.protocol import MAX_MESSAGE_BYTES, VERSION, receive, send
from evaluation.configs.loader import ROOT, load_config, normalize_config
from evaluation.bridge.remote_env import RemoteEnvironment
from evaluation.workers.server import serve


class FakeEnvironment:
    def __init__(self, options, assets):
        self.context = {"task_id": "test", "actions": {}}
        self.initial = {"joint_position": np.zeros(1)}
        self.initial_info = {}
        self.description = self.obstacles = None
        self.closed = False

    def step(self, action):
        return {"observation": self.initial, "reward": 1.0, "terminated": False,
                "truncated": True, "info": {"success": False}}

    def close(self):
        self.closed = True


class WorkerLifecycleTests(unittest.TestCase):
    def session(self):
        client, worker = socket.socketpair()
        client.settimeout(3)
        instances = []

        def factory(options, assets):
            instance = FakeEnvironment(options, assets)
            instances.append(instance)
            return instance

        thread = threading.Thread(target=serve, args=(worker, factory), daemon=True)
        thread.start()
        self.addCleanup(thread.join, 3)
        self.addCleanup(client.close)
        return client, instances

    def request(self, connection, operation, **arguments):
        send(connection, {"id": 1, "operation": operation, **arguments})
        return receive(connection)

    def test_initialization_step_terminal_rejection_and_cleanup(self):
        client, instances = self.session()
        reply = self.request(client, "initialize", options={}, asset_directory="unused")
        self.assertEqual(reply["id"], 1)
        np.testing.assert_array_equal(reply["result"]["observation"]["joint_position"], [0])
        self.assertTrue(self.request(client, "step", action={})["result"]["truncated"])
        reply = self.request(client, "step", action={})
        self.assertEqual(reply["status"], "error")
        self.assertEqual(reply["error"]["type"], "ValueError")
        with self.assertRaises(EOFError):
            receive(client)
        self.assertTrue(instances[0].closed)

    def test_step_before_initialize_and_duplicate_initialize(self):
        client, _ = self.session()
        self.assertEqual(self.request(client, "step", action={})["status"], "error")
        client, _ = self.session()
        self.request(client, "initialize", options={}, asset_directory="unused")
        self.assertEqual(self.request(client, "initialize", options={}, asset_directory="unused")["status"], "error")

    def test_explicit_close(self):
        client, instances = self.session()
        self.request(client, "initialize", options={}, asset_directory="unused")
        self.assertEqual(self.request(client, "close")["status"], "ok")
        with self.assertRaises(EOFError):
            receive(client)
        self.assertTrue(instances[0].closed)

    def test_timeout_and_startup_failure_reap_child(self):
        with tempfile.TemporaryDirectory() as directory:
            script = Path(directory) / "worker.py"
            for body in ("import time; time.sleep(30)", "raise SystemExit(1)"):
                script.write_text(body)
                import subprocess
                real_popen = subprocess.Popen
                children = []

                def launch(*args, **kwargs):
                    child = real_popen(*args, **kwargs)
                    children.append(child)
                    return child

                with patch("evaluation.bridge.remote_env.subprocess.Popen", side_effect=launch):
                    with self.assertRaisesRegex(RuntimeError, "failed or timed out"):
                        RemoteEnvironment(python=sys.executable, options={}, worker=script, timeout=0.1)
                self.assertIsNotNone(children[0].poll())


class WireValidationTests(unittest.TestCase):
    def decode(self, message):
        first, second = socket.socketpair()
        try:
            raw = json.dumps(message).encode()
            first.sendall(struct.pack("!I", len(raw)) + raw)
            return receive(second)
        finally:
            first.close()
            second.close()

    def test_bad_version_shape_dtype_and_nonfinite_json(self):
        for message in (
            {"version": -1, "payload": {}},
            {"version": VERSION, "payload": {"__ndarray__": "AAAAAA==", "dtype": "<f4", "shape": [-1]}},
            {"version": VERSION, "payload": {"__ndarray__": "AAAAAA==", "dtype": "<f4", "shape": [2]}},
            {"version": VERSION, "payload": {"__ndarray__": "", "dtype": "O", "shape": [0]}},
            {"version": VERSION, "payload": {"value": float("nan")}},
        ):
            with self.subTest(message=message), self.assertRaises(ValueError):
                self.decode(message)

    def test_oversize_frame_rejected_before_reading_body(self):
        first, second = socket.socketpair()
        try:
            first.sendall(struct.pack("!I", MAX_MESSAGE_BYTES + 1))
            with self.assertRaisesRegex(ValueError, "too large"):
                receive(second)
        finally:
            first.close()
            second.close()


class ConfigTests(unittest.TestCase):
    def test_environment_paths_resolve_beside_config(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "config.yaml"
            path.write_text(yaml.safe_dump({"benchmark": "custom", "robot": "robot.yaml", "task": "example"}))
            config = load_config(path)
            self.assertEqual(config["robot"], str(root / "robot.yaml"))
            self.assertEqual(config["task"], "example")

    def test_rejects_runtime_settings_in_environment_config(self):
        for update in ({"benchmark": ""}, {"repository": "elsewhere"}, {"worker": {"timeout": 0}},
                       {"controller": {"model": "test"}}, {"model": "test"},
                       {"manipulation": {"mode": "configured"}}, {"viewer": {}}, {"output": {}},
                       {"environment": []}):
            with self.subTest(update=update), self.assertRaises(ValueError):
                normalize_config({"benchmark": "byorobotsim", **update})

    def test_runtime_flags_and_interpreter_symlink(self):
        from evaluation.runner import build_parser, run
        with tempfile.TemporaryDirectory() as directory:
            python = Path(directory) / "python"
            python.symlink_to(sys.executable)
            args = build_parser().parse_args([
                "--eval-config", "unused.json", "--model", "planner-model", "--actor-model", "actor-model",
                "--worker-python", str(python), "--worker-timeout", "7", "--no-viewer", "--joint-tools-only",
            ])
            with patch("evaluation.runner.RemoteEnvironment", side_effect=RuntimeError("test launch")) as remote:
                with self.assertRaisesRegex(RuntimeError, "test launch"):
                    run({"benchmark": "byorobotsim", "task": "example"}, args)
            self.assertEqual(remote.call_args.kwargs["python"], python)
            self.assertEqual(remote.call_args.kwargs["timeout"], 7)
            self.assertNotIn("model", remote.call_args.kwargs["options"])
            self.assertEqual(args.actor_model, "actor-model")

    def test_example_config_runs_real_byorobotsim_with_model_double(self):
        from evaluation.runner import main

        def complete(client, instructions, payload, image_groups, *, tools=()):
            self.assertTrue(image_groups)
            if client.role == "planner":
                return {"subgoals": [{"id": "observe", "detail": "Observe", "success_criteria": "Observed"}]}
            return {"action": "tool", "tool": "command_joints",
                    "args": {"joint_deltas": {}, "grippers": {}, "steps": 1}}

        config = load_config(ROOT / "evaluation/configs/cube_stack.yaml")
        config["steps"] = 1
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.yaml"
            path.write_text(yaml.safe_dump(config))
            with patch.dict("os.environ", {"OPENAI_API_KEY": "test-only"}), \
                    patch("controller.agents.client.OpenAIAgentClient.complete", complete):
                report = main(["--eval-config", str(path), "--model", "test", "--no-viewer",
                               "--joint-tools-only", "--log-dir", directory])
            self.assertEqual(report["steps"], 1)
            self.assertEqual(report["benchmark"]["name"], "byorobotsim")
            self.assertEqual(yaml.safe_load((Path(report["log_dir"]) / "eval_config.yaml").read_text()), config)
            self.assertEqual(json.loads((Path(report["log_dir"]) / "report.json").read_text()), report)


if __name__ == "__main__":
    unittest.main()
