"""Benchmark-neutral assets, process isolation, and optional real LIBERO smoke."""

import json
import yaml
import os
from pathlib import Path
import socket
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from controller.tools.manipulation import RobotDescription, prepare_robot
from evaluation.protocol import receive, send
from evaluation.remote_env import RemoteEnvironment


IDENTITY = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
ROOT = Path(__file__).resolve().parents[1]


class DescriptionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / "source.urdf").write_text('''<robot name="generic">
    <link name="base"/><link name="tool"/>
    <joint name="joint" type="revolute">
        <parent link="base"/><child link="tool"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
    </joint>
</robot>''')
        self.description = RobotDescription(
            registration={"asset_root": str(self.root), "urdf": "source.urdf",
                          "base_link": "base", "tool_link": "tool", "gripper_id": "franka_panda",
                          "active_joints": ["joint"], "default_joints": {"joint": 0},
                          "tool_from_grasp": IDENTITY},
            metadata={"gripper_id": "franka_panda", "joint_map": {"joint": "observed_joint"},
                      "tool_from_grasp": IDENTITY}, world_from_base=IDENTITY,
        )

    def test_generic_robot_does_not_import_byorobotsim_and_reuses_physical_cache(self):
        with patch.dict(sys.modules, {"byorobotsim.sim.core": None}):
            first = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
            moved = prepare_robot(robot=self.description, cache_dir=self.root / "cache",
                                  mount=dict(IDENTITY, position=[1, 0, 0]))
        self.assertEqual(first.directory, moved.directory)
        self.assertNotEqual(first.placement_directory, moved.placement_directory)
        self.assertEqual(first.metadata["joint_map"], {"joint": "observed_joint"})
        (first.directory / "robot.urdf").write_text("broken")
        repaired = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        self.assertIn('<robot name="generic">', (repaired.directory / "robot.urdf").read_text())

    def test_rejects_missing_joint_mapping_and_invalid_defaults(self):
        self.description.metadata["joint_map"] = {"absent": "observed_joint"}
        with self.assertRaisesRegex(ValueError, "active joints"):
            prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        self.description.metadata["joint_map"] = {"joint": "observed_joint"}
        self.description.registration["default_joints"] = {"joint": 2}
        with self.assertRaisesRegex(ValueError, "outside URDF limits"):
            prepare_robot(robot=self.description, cache_dir=self.root / "cache")

    def test_mesh_contents_change_cache_and_external_assets_rejected(self):
        source = self.root / "source.urdf"
        source.write_text(source.read_text().replace('<link name="base"/>', '''<link name="base">
    <visual><geometry><mesh filename="mesh.obj"/></geometry></visual></link>'''))
        mesh = self.root / "mesh.obj"
        mesh.write_text("v 0 0 0\n")
        first = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        mesh.write_text("v 0 0 1\n")
        second = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        self.assertNotEqual(first.directory, second.directory)
        source.write_text(source.read_text().replace('mesh.obj', '../outside.obj'))
        with self.assertRaises(ValueError):
            prepare_robot(robot=self.description, cache_dir=self.root / "cache")


class ProtocolTests(unittest.TestCase):
    def test_roundtrip_preserves_array_shape_dtype_and_pixels(self):
        first, second = socket.socketpair()
        self.addCleanup(first.close)
        self.addCleanup(second.close)
        rgb = np.arange(60, dtype=np.uint8).reshape(4, 5, 3)[::-1]
        send(first, {"rgb": rgb, "scalar": np.float32(1)})
        reply = receive(second)
        np.testing.assert_array_equal(reply["rgb"], rgb)
        self.assertEqual(reply["rgb"].dtype, rgb.dtype)
        with self.assertRaises(ValueError):
            send(first, {"bad": np.array([object()])})

    def test_worker_errors_and_shutdown_reap_child(self):
        with tempfile.TemporaryDirectory() as directory:
            worker = Path(directory) / "worker.py"
            worker.write_text('''import socket, sys
sys.path.insert(0, sys.argv[0].rsplit('/', 1)[0])
''' + f'sys.path.insert(0, {str(ROOT / "evaluation")!r})\n' + '''from protocol import receive, send
connection = socket.socket(fileno=int(sys.argv[-1]))
request = receive(connection)
send(connection, {"id": request["id"], "status": "ok", "result": {"context": {"actions": {"robot": {"low": [-1], "high": [1], "dtype": "float32"}}},
                  "robot_description": None, "observation": {}, "info": {}}})
request = receive(connection)
send(connection, {"id": request["id"], "status": "error", "error": {"message": "deliberate step failure"}})
''')
            env = RemoteEnvironment(python=sys.executable, options={}, worker=worker, timeout=10)
            with self.assertRaisesRegex(RuntimeError, "deliberate step failure"):
                env.step({"robot": np.array([0], dtype=np.float32)})
            env.close()
            env.close()
            self.assertIsNotNone(env._process.poll())
            self.assertFalse(Path(env._temporary.name).exists())


@unittest.skipUnless(os.environ.get("LIBERO_PYTHON"), "Set LIBERO_PYTHON for isolated real-simulator tests")
class LiberoIntegrationTests(unittest.TestCase):
    def options(self):
        return {"task_suite": "libero_spatial",
                "task": "0", "seed": 0, "steps": 2, "settle_steps": 2, "control_frequency": 20,
                "image_size": 64, "init_state_index": 0, "cameras": ["agentview", "robot0_eye_in_hand"]}

    def test_real_reset_export_camera_and_absolute_joint_hold(self):
        with RemoteEnvironment(python=os.environ["LIBERO_PYTHON"], options=self.options(), timeout=180) as env:
            import xml.etree.ElementTree as ET
            root = ET.parse(Path(env.robot_description["registration"]["asset_root"]) / "robot.urdf").getroot()
            visuals = root.findall("./link/visual")
            collisions = root.findall("./link/collision")
            # Robosuite's hidden group-0 proxies must not overlap visible meshes.
            self.assertTrue(visuals)
            self.assertTrue(collisions)
            self.assertFalse({item.get("name") for item in visuals}
                             & {item.get("name") for item in collisions})
            colors = [np.fromstring(item.find("material/color").get("rgba"), sep=" ") for item in visuals]
            self.assertTrue(any(np.allclose(color, [0.901961, 0.921569, 0.929412, 1]) for color in colors))
            self.assertTrue(any(np.allclose(color, [0.250980, 0.250980, 0.250980, 1]) for color in colors))
            self.assertTrue(env.context["description"])
            self.assertNotIn("object-state", env.initial_observation)
            self.assertTrue(env.obstacles)
            from manipulation_tools.contracts import SceneRequest
            SceneRequest.model_validate({"session_id": "test", "obstacles": env.obstacles})
            spec = env.context["actions"]["robot"]
            limits = np.array(list(spec["joint_target_ranges"].values()))
            q = env.initial_observation["joint_position"]
            action = np.r_[2 * (q - limits[:, 0]) / (limits[:, 1] - limits[:, 0]) - 1, -1].astype(np.float32)
            obs, _, terminated, truncated, _ = env.step({"robot": action})
            np.testing.assert_allclose(obs["joint_position"], q, atol=0.03)
            self.assertFalse(truncated)
            self.assertEqual(obs["camera_rgb"]["agentview"].shape, (64, 64, 3))
            self.assertEqual(obs["camera_depth"]["agentview"].shape, (64, 64))
            self.assertTrue(np.isfinite(obs["camera_depth"]["agentview"]).all())
            with tempfile.TemporaryDirectory() as cache:
                prepared = prepare_robot(robot=RobotDescription(**env.robot_description), cache_dir=cache)
                from yourdfpy import URDF
                robot = URDF.load(str(prepared.directory / "robot.urdf"), load_meshes=False,
                                  load_collision_meshes=False)
                joints = dict(zip(env.context["joint_ids"], obs["joint_position"]))
                # Gripper finger positions do not affect the exported grip-site frame.
                robot.update_cfg(joints)
                registration = prepared.registration
                np.testing.assert_allclose(registration["tool_from_grasp"]["position"], [0, 0, -0.097], atol=1e-8)
                np.testing.assert_allclose(registration["tool_from_grasp"]["quaternion_wxyz"], [1, 0, 0, 0], atol=1e-8)
                transform = robot.get_transform(registration["tool_link"], registration["base_link"])
                from controller.tools.geometry import rotation

                def matrix(value):
                    result = np.eye(4)
                    result[:3, :3] = rotation(value["quaternion_wxyz"])
                    result[:3, 3] = value["position"]
                    return result
                expected = matrix(prepared.world_from_base) @ transform
                measured = matrix(obs["manipulation_obs"]["world_tool_pose"])
                np.testing.assert_allclose(expected, measured, atol=1e-6)
            _, _, terminated, truncated, info = env.step({"robot": action})
            self.assertTrue(terminated or truncated)

    def test_cli_runs_standard_controller_with_mock_model_transport(self):
        from evaluation.runner import main
        from evaluation.config import load_config

        def complete(client, instructions, payload, image_groups):
            self.assertTrue(image_groups)
            if client.role == "planner":
                return {"subgoals": [{"id": "observe", "detail": "Observe", "success_criteria": "Observed"}]}
            return {"action": "tool", "tool": "command_joints",
                    "args": {"joint_deltas": {}, "grippers": {}, "steps": 1}}

        from manipulation_tools.contracts import Register, SceneRequest
        client = Mock()
        client.register.side_effect = lambda **spec: (Register.model_validate(spec) and {"kinematics_id": "test"})
        client.scene.side_effect = lambda **spec: (SceneRequest.model_validate(spec) and {"scene_id": "test-scene"})
        for automatic in (False, True):
            with self.subTest(automatic=automatic), tempfile.TemporaryDirectory() as logs, \
                    patch.dict(os.environ, {"OPENAI_API_KEY": "test-only"}), \
                    patch("controller.agents.client.OpenAIAgentClient.complete", complete), \
                    patch("controller.tools.manipulation.setup.Client", return_value=client):
                config = load_config(ROOT / "evaluation/configs/libero-pro.yaml")
                config.update(steps=2, image_size=64)
                config_path = Path(logs) / "config.yaml"
                config_path.write_text(yaml.safe_dump(config))
                report = main(["--eval-config", str(config_path), "--model", "test", "--no-viewer",
                               "--worker-python", os.environ["LIBERO_PYTHON"],
                               "--cache-dir", str(Path(logs) / "cache"), "--log-dir", logs,
                               *([] if automatic else ["--joint-tools-only"])])
                self.assertEqual(report["steps"], 2)
                self.assertEqual(json.loads((Path(logs) / "report.json").read_text()), report)
        client.register.assert_called_once()
        self.assertEqual(client.register.call_args.kwargs["gripper_id"], "franka_panda")
        client.scene.assert_called_once()

    @unittest.skipUnless(os.environ.get("LIBERO_PRO_DATA_ROOT"), "Set LIBERO_PRO_DATA_ROOT for downloaded Pro assets")
    def test_published_task_perturbation_uses_bddl_instruction(self):
        options = dict(self.options(), task_suite="libero_spatial_task",
                       data_root=os.environ["LIBERO_PRO_DATA_ROOT"], export_robot=False)
        with RemoteEnvironment(python=os.environ["LIBERO_PYTHON"], options=options) as env:
            self.assertEqual(env.context["task_suite"], "libero_spatial_task")
            # This variant selects the bowl NOT between the landmarks. The
            # filename retains the original relation and must not be used.
            self.assertIn("not between", env.context["description"].lower())
            self.assertNotEqual(env.context["description"].strip(),
                                env.context["task_id"].replace("_", " "))



if __name__ == "__main__":
    unittest.main()
