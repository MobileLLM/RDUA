"""Exercise the RGB-D information boundary through real sockets and offline namespaces."""

from __future__ import annotations

from dataclasses import replace
import io
import json
import os
from pathlib import Path
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np

from codesign.coding.cli import parse_args
from codesign.coding.config import RunConfig
from codesign.coding.evaluation import Evaluator
from codesign.coding.evaluation.controller import IsolatedController
from codesign.coding.inputs.rgbd import enable_depth
from codesign.coding.protocol.context import PlannerAssets
from codesign.coding.protocol.rgbd import camera_observation, load_capture, point_cloud
from codesign.coding.protocol.simulator import Simulator
from codesign.coding.protocol.wire import MAX_MESSAGE_BYTES, receive, send
from codesign.coding.sandbox import Sandbox
from codesign.coding.services.simulation import SimulationService
from codesign.coding.task_suite import REPOSITORY_ROOT, TaskSuite
from byorobotsim.controller import BaseController


EXAMPLES = REPOSITORY_ROOT / "docs/coding/examples"
OBSERVATION_KEYS = {"joint_position", "joint_velocity", "joint_effort", "rgbd"}
CONTEXT_KEYS = {"task_id", "control_timestep", "joint_ids", "actions", "joint_action_space",
                "input_type", "episode_seed", "cameras", "main_camera"}
FRAME_KEYS = {"rgb", "depth_m", "valid_depth", "intrinsics", "camera_to_world",
              "near_m", "far_m", "time_sec"}
SENSOR_CONTROLLER = '''from pathlib import Path
import importlib.util
from byorobotsim.controller import BaseController

class SensorController(BaseController):
    def control(self, obs):
        assert set(obs) == {'joint_position', 'joint_velocity', 'joint_effort', 'rgbd'}
        assert 'planning' not in self.context
        assert not Path('/work/report.json').exists()
        assert not Path('/work/results.log').exists()
        assert not Path('/work/demo').exists()
        assert importlib.util.find_spec('byorobotsim.envs') is None
        assert importlib.util.find_spec('byorobotsim.sim.engines') is None
        for frame in obs['rgbd'].values():
            assert frame['depth_m'].dtype.name == 'float32'
            assert frame['valid_depth'].any()
        positions = dict(zip(self.context['joint_ids'], obs['joint_position']))
        targets, grippers = {}, {}
        for spec in self.context['actions'].values():
            targets.update({joint: positions[joint] for joint in spec['joint_target_ranges']})
            grippers.update({joint: 0.0 for joint in spec['ids']
                             if joint not in spec['joint_target_ranges']})
        return self.joint_targets_to_action(targets, grippers=grippers)
'''


class HoldingController(BaseController):
    """Hold robot joints using only public proprioception and action specifications."""

    def control(self, observation):
        """Preserve measured joint positions and keep logical grippers open."""
        positions = dict(zip(self.context["joint_ids"], observation["joint_position"]))
        targets, grippers = {}, {}
        for spec in self.context["actions"].values():
            targets.update({joint: positions[joint] for joint in spec["joint_target_ranges"]})
            grippers.update({joint: 0.0 for joint in spec["ids"] if joint not in spec["joint_target_ranges"]})
        return self.joint_targets_to_action(targets, grippers=grippers)


class RGBDContractTests(unittest.TestCase):
    """Check projection, mode validation and bounded numeric transport."""

    def test_cli_and_direct_settings_validate_the_input_mode(self):
        """Keep ground truth as the default and reject unrecognized modes."""
        with tempfile.TemporaryDirectory() as temporary:
            arguments = ["--suite", "suite01-easy-1", "--layout", "layout01", "--style", "style01",
                         "--model", "unused", "--output", str(Path(temporary) / "run")]
            self.assertEqual(parse_args(arguments).input_type, "ground_truth")
            self.assertEqual(parse_args(arguments + ["--input-type", "rgbd"]).input_type, "rgbd")
            with self.assertRaisesRegex(ValueError, "--input-type"):
                replace(parse_args(arguments), input_type="unknown")

    def test_camera_export_drops_extra_native_fields_and_invalid_depth(self):
        """Export sensor values explicitly rather than serializing a native object."""
        native = SimpleNamespace(
            rgb=np.zeros((2, 2, 3), np.uint8), depth_m=np.array([[2., np.nan], [.1, 10.]]),
            intrinsics=np.eye(3), camera_to_world=np.eye(4), near_m=.1, far_m=10., time_sec=0.,
            scene_xml="PRIVATE", object_poses="PRIVATE", segmentation="PRIVATE",
        )
        frame = camera_observation(native)
        self.assertEqual(set(frame), FRAME_KEYS)
        np.testing.assert_array_equal(frame["valid_depth"], [[True, False], [False, False]])
        np.testing.assert_array_equal(frame["depth_m"], [[2., 0.], [0., 0.]])
        native.depth_m = None
        with self.assertRaisesRegex(RuntimeError, "requires depth"):
            camera_observation(native)

    def test_point_cloud_respects_axial_depth_calibration_and_pixel_centres(self):
        """Verify known pixels map to independently calculated world coordinates."""
        frame = {
            "depth_m": np.array([[2., 0.], [4., 6.]]), "valid_depth": np.array([[1, 0], [1, 1]], bool),
            "intrinsics": np.diag([2., 2., 1.]), "camera_to_world": np.eye(4),
            "rgb": np.arange(12, dtype=np.uint8).reshape(2, 2, 3),
        }
        frame["camera_to_world"][:3, 3] = [1, 2, 3]
        points, colors = point_cloud(frame)
        np.testing.assert_allclose(points, [[1, 2, 5], [1, 4, 7], [4, 5, 9]])
        np.testing.assert_array_equal(colors, frame["rgb"][[0, 1, 1], [0, 0, 1]])
        self.assertEqual(point_cloud(frame, stride=2)[0].shape, (1, 3))

    def test_depth_is_explicitly_enabled_without_mutating_authored_cameras(self):
        """Override depth=false in a private copy before native serialization."""
        from byorobotsim.sim.core.workspace import WorkspaceCamera

        camera = WorkspaceCamera("main", ((0., 0., 0.), (1., 0., 0., 0.)), .7, (64, 64), .01, 25., depth=False)
        # enable_depth operates on the benchmark's immutable workspace record.
        from byorobotsim.sim.core.workspace_library import resolve_workspace
        from codesign.coding.task_suite import INPUT_ROOT

        workspace, _ = resolve_workspace(INPUT_ROOT / "workspace", "door",
                                         workspace_layout="layout01", workspace_style="style01")
        workspace = replace(workspace, rendering=replace(workspace.rendering, cameras=(camera,)))
        modified = enable_depth(workspace)
        self.assertFalse(workspace.rendering.cameras[0].depth)
        self.assertTrue(modified.rendering.cameras[0].depth)
        self.assertEqual(modified.rendering.cameras[0].resolution, (512, 512))

    def test_large_sensor_arrays_round_trip_and_reject_malformed_buffers(self):
        """Transport numeric pixels without unbounded shapes or executable objects."""
        for array in (np.zeros((64, 64, 3), np.uint8), np.ones((64, 64), np.float32),
                      np.ones((64, 64), bool), np.ones((64, 64), dtype=">f4")):
            stream = io.BytesIO()
            send(stream, {"image": array})
            self.assertIn(b'"__buffer__"', stream.getvalue())
            stream.seek(0)
            result = receive(stream)["image"]
            self.assertEqual(result.dtype, array.dtype)
            np.testing.assert_array_equal(result, array)
        for message in (
            {"__buffer__": "", "dtype": "object", "shape": [0]},
            {"__buffer__": "", "dtype": "float32", "shape": [MAX_MESSAGE_BYTES]},
            {"__buffer__": "AAAA", "dtype": "float32", "shape": [1]},
            {"__buffer__": "", "dtype": "uint8", "shape": [-1]},
        ):
            with self.subTest(message=message), self.assertRaises(ValueError):
                receive(io.BytesIO(json.dumps(message).encode() + b"\n"))

    def test_sensor_context_cannot_materialize_a_scene(self):
        """Refuse mixed sensor/ground-truth contexts before writing planner files."""
        assets = PlannerAssets()
        self.assertEqual(assets.unpack({"input_type": "rgbd"}), {"input_type": "rgbd"})
        self.assertIsNone(assets.directory)
        with self.assertRaisesRegex(ValueError, "must not contain"):
            assets.unpack({"input_type": "rgbd", "planning": {"scene_xml": "PRIVATE"}})
        self.assertIsNone(assets.directory)


class RGBDPipelineTests(unittest.TestCase):
    """Run real MuJoCo captures, trials and final workers against a short door task."""

    @classmethod
    def setUpClass(cls):
        """Prepare one private benchmark and a stationary standalone submission."""
        cls.temporary = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temporary.cleanup)
        cls.config = RunConfig(
            suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
            output=Path(cls.temporary.name) / "run", robot_kind="franka", input_type="rgbd",
            trial_seeds=(0, 1), score_seeds=(100,), episode_seconds=.04, max_trials=4, score_workers=1,
        )
        cls.sandbox = Sandbox(cls.config.sandbox_dir)
        cls.addClassCleanup(cls.sandbox.close)
        cls.suite = TaskSuite(cls.config, cls.sandbox)
        cls.design = cls.sandbox.work / "design"
        (cls.design / "controllers").mkdir()
        for name in ("robot", "mount"):
            (cls.design / f"{name}.yaml").write_text((EXAMPLES / f"franka_{name}.yaml").read_text())
        for task in cls.suite.tasks:
            (cls.design / f"controllers/{task}.py").write_text(SENSOR_CONTROLLER)

    def assert_sensors(self, observation):
        """Check the complete visible schema and calibrated depth for every camera."""
        self.assertEqual(set(observation), OBSERVATION_KEYS)
        self.assertEqual(set(observation["rgbd"]), set(self.suite.cameras))
        for frame in observation["rgbd"].values():
            self.assertEqual(set(frame), FRAME_KEYS)
            self.assertEqual(frame["rgb"].shape, (512, 512, 3))
            self.assertEqual(frame["depth_m"].shape, (512, 512))
            self.assertTrue(frame["valid_depth"].any())
            self.assertEqual(frame["depth_m"].dtype, np.float32)
            self.assertTrue(np.isfinite(frame["depth_m"]).all())

    def test_initial_export_contains_only_sensor_files_and_public_interfaces(self):
        """Withhold scene sources/assets and final seeds while preserving task-specific views."""
        root = self.sandbox.public / "inputs"
        manifest = json.loads((root / "manifest.json").read_text())
        self.assertEqual(set(manifest), {"input_type", "image_size", "cameras", "main_camera",
                                         "mount_ids", "tasks", "conventions"})
        self.assertEqual(manifest["mount_ids"], list(self.suite.mount_ids))
        for path in root.rglob("*"):
            if path.is_file():
                self.assertIn(path.name, {"manifest.json", "rgb.png", "depth.npy", "depth_preview.png", "calibration.json"})
        images = []
        for task in manifest["tasks"]:
            self.assertEqual(set(task), {"task_id", "instruction", "captures"})
            self.assertEqual({capture["seed"] for capture in task["captures"]}, {0, 1})
            frame = load_capture(root / task["captures"][0]["directory"])
            self.assertTrue((frame["depth_m"] > 0).any())
            images.append(frame["rgb"])
        self.assertFalse(np.array_equal(*images))  # Open and closed initial scenarios differ.
        self.assertFalse((self.sandbox.private / "trials").exists())
        self.assertNotIn("inputs/workspace", (self.sandbox.work / "AGENTS.md").read_text())
        self.sandbox.verify(imports=("simulator", "rgbd", "byorobotsim.controller"),
                            forbidden_imports=("byorobotsim.envs", "byorobotsim.sim.engines"),
                            hidden_paths=(REPOSITORY_ROOT,))

    def test_live_socket_withholds_scene_queries_privileged_state_and_metrics(self):
        """Inspect raw service replies and verify query attempts cannot change the host mode."""
        with SimulationService(self.config, self.sandbox, self.suite) as service:
            with Simulator(str(service.path)) as sim:
                with patch("codesign.coding.task_suite._MetadataController.from_environment",
                           side_effect=AssertionError("Scene exporter called")):
                    observation = sim.reset("open_door", self.design)
                self.assertEqual(set(sim.context), CONTEXT_KEYS)
                self.assertIsNone(sim._assets.directory)
                self.assert_sensors(observation)
                fresh = sim.observe()
                np.testing.assert_array_equal(fresh["rgbd"]["main"]["depth_m"], observation["rgbd"]["main"]["depth_m"])
                self.assertEqual(service.trials, 1)
                self.assertEqual(set(sim.render_rgbd()), FRAME_KEYS)
                np.testing.assert_allclose(sim.render(), fresh["rgbd"]["main"]["rgb"], atol=1)
                for operation, payload in (
                    ("get_mjcf", {}), ("get_dsl", {}), ("context", {}),
                    ("observe", {"input_type": "ground_truth"}),
                    ("render", {"camera": "main", "privileged": True}),
                    ("rgbd", {"camera": "../../private/scene.xml"}),
                ):
                    with self.subTest(operation=operation), self.assertRaisesRegex(RuntimeError, "invalid_request|invalid_camera"):
                        sim._request(operation, **payload)
                self.assertEqual(service.trials, 1)
                controller = HoldingController(sim.context)
                while not sim.done:
                    reply = sim.step(controller.control(observation))
                    self.assertEqual(set(reply["diagnostics"]), {"time_sec"})
                    observation = reply["observation"]
                    self.assert_sensors(observation)
                self.assertNotIn("metrics", sim.last_result)
                self.assertEqual(sim.close(), sim.last_result)
                private_result = json.loads((self.sandbox.private / "trials/0001/result.json").read_text())
                self.assertIn("metrics", private_result)
            # Exercise the design agent's actual namespace and public client too.
            self.sandbox.expose_socket(service.path)
            client = '''from pathlib import Path
import importlib.util
from simulator import Simulator
assert not Path('/data/jxg/MobilizeAnything').exists()
assert importlib.util.find_spec('byorobotsim.envs') is None
assert importlib.util.find_spec('byorobotsim.sim.engines') is None
assert not list(Path('/opt/codesign/inputs').rglob('*.yaml'))
assert not list(Path('/opt/codesign/inputs').rglob('*.xml'))
with Simulator() as sim:
    obs = sim.reset('open_door')
    assert 'planning' not in sim.context
    assert set(obs) == {'joint_position', 'joint_velocity', 'joint_effort', 'rgbd'}
    assert sim.observe()['rgbd']['main']['valid_depth'].any()
    sim.reset('close_door')
    assert 'metrics' not in sim.previous_result
    assert 'metrics' not in sim.close()
print('Sensor-only design namespace verified')
'''
            result = self.sandbox.run(["/opt/venv/bin/python", "-c", client],
                                      capture_output=True, text=True, timeout=60)
            self.assertIn("namespace verified", result.stdout)
            self.assertEqual(service.trials, 3)

    def test_observation_allowlist_ignores_unexpected_environment_fields(self):
        """Reject implicit forwarding even if a native environment adds sensitive fields."""
        from codesign.coding.protocol.rgbd import load_capture

        manifest = json.loads((self.sandbox.public / "inputs/manifest.json").read_text())
        frame = load_capture(self.sandbox.public / "inputs" / manifest["tasks"][0]["captures"][0]["directory"])
        native = SimpleNamespace(**{key: frame[key] for key in FRAME_KEYS if key != "valid_depth"})
        env = SimpleNamespace(runtime=SimpleNamespace(capture_camera=lambda camera: native))
        observation = {key: np.zeros(1) for key in OBSERVATION_KEYS - {"rgbd"}}
        observation.update(privileged_obs={"object_xyz": [1, 2, 3]}, scene_xml="PRIVATE", secret="PRIVATE")
        public = self.suite.agent_observation(env, observation)
        self.assert_sensors(public)
        self.assertNotIn("PRIVATE", json.dumps(public, default=lambda value: value.tolist()))

    def test_offline_scoring_uses_sensor_contract_and_hides_reports_from_workers(self):
        """Execute real isolated controllers with no scene context or neighboring score artifacts."""
        report = Evaluator(self.config, self.suite).finalize({"exit_code": 0, "stop_reason": "completed"})
        self.assertEqual(report["input_type"], "rgbd")
        self.assertEqual(report["status"], "completed", report["episodes"])
        self.assertTrue(all(row["completed"] for row in report["episodes"]))
        self.assertTrue(all(row["steps"] == 2 for row in report["episodes"]))

    def test_worker_rejects_controllers_requiring_privileged_metadata(self):
        """Enforce the sensor contract before invoking submitted controller code."""
        with tempfile.TemporaryDirectory(dir=self.temporary.name) as temporary:
            frozen = Path(temporary)
            (frozen / "controllers").mkdir()
            (frozen / "mount.yaml").write_text("own mount")
            source = SENSOR_CONTROLLER.replace("class SensorController(BaseController):",
                                              "class SensorController(BaseController):\n    requires_privileged_obs = True")
            (frozen / "controllers/test.py").write_text(source)
            stderr = frozen / "stderr"
            controller = IsolatedController({"input_type": "rgbd", "episode_seed": 0}, self.config.sandbox_dir,
                                            frozen, "test", 30, stderr)
            try:
                with self.assertRaisesRegex(RuntimeError, "worker exited"):
                    controller.control({})
            finally:
                controller.close()
            self.assertIn("without privileged planning metadata", stderr.read_text())


if __name__ == "__main__":
    unittest.main()
