"""Benchmark-neutral robot assets and worker process isolation."""

import socket
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from controller.tools.manipulation import RobotDescription, prepare_robot
from evaluation.bridge.protocol import receive, send
from evaluation.bridge.remote_env import RemoteEnvironment

IDENTITY = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
ROOT = Path(__file__).resolve().parents[1]


class DescriptionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        (self.root / "source.urdf").write_text("""<robot name="generic">
    <link name="base"/><link name="tool"/>
    <joint name="joint" type="revolute">
        <parent link="base"/><child link="tool"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
    </joint>
</robot>""")
        self.description = RobotDescription(
            registration={
                "asset_root": str(self.root),
                "urdf": "source.urdf",
                "base_link": "base",
                "tool_link": "tool",
                "gripper_id": "franka_panda",
                "active_joints": ["joint"],
                "default_joints": {"joint": 0},
                "tool_from_grasp": IDENTITY,
            },
            metadata={
                "gripper_id": "franka_panda",
                "joint_map": {"joint": "observed_joint"},
                "tool_from_grasp": IDENTITY,
            },
            world_from_base=IDENTITY,
        )

    def test_generic_robot_does_not_import_byorobotsim_and_reuses_physical_cache(self):
        with patch.dict(sys.modules, {"byorobotsim.sim.core": None}):
            first = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
            moved = prepare_robot(
                robot=self.description,
                cache_dir=self.root / "cache",
                mount=dict(IDENTITY, position=[1, 0, 0]),
            )
        self.assertEqual(first.directory, moved.directory)
        self.assertNotEqual(first.placement_directory, moved.placement_directory)
        self.assertEqual(first.metadata["joint_map"], {"joint": "observed_joint"})
        (first.directory / "robot.urdf").write_text("broken")
        repaired = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        self.assertIn(
            '<robot name="generic">', (repaired.directory / "robot.urdf").read_text()
        )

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
        source.write_text(
            source.read_text().replace(
                '<link name="base"/>',
                """<link name="base">
    <visual><geometry><mesh filename="mesh.obj"/></geometry></visual></link>""",
            )
        )
        mesh = self.root / "mesh.obj"
        mesh.write_text("v 0 0 0\n")
        first = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        mesh.write_text("v 0 0 1\n")
        second = prepare_robot(robot=self.description, cache_dir=self.root / "cache")
        self.assertNotEqual(first.directory, second.directory)
        source.write_text(source.read_text().replace("mesh.obj", "../outside.obj"))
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
            worker.write_text(
                """import socket, sys
sys.path.insert(0, sys.argv[0].rsplit('/', 1)[0])
"""
                + f"sys.path.insert(0, {str(ROOT)!r})\n"
                + """from evaluation.bridge.protocol import receive, send
connection = socket.socket(fileno=int(sys.argv[-1]))
request = receive(connection)
send(connection, {"id": request["id"], "status": "ok", "result": {"context": {"actions": {"robot": {"low": [-1], "high": [1], "dtype": "float32"}}},
                  "robot_description": None, "observation": {}, "info": {}}})
request = receive(connection)
send(connection, {"id": request["id"], "status": "error", "error": {"message": "deliberate step failure"}})
"""
            )
            env = RemoteEnvironment(
                python=sys.executable, options={}, worker=worker, timeout=10
            )
            with self.assertRaisesRegex(RuntimeError, "deliberate step failure"):
                env.step({"robot": np.array([0], dtype=np.float32)})
            env.close()
            env.close()
            self.assertIsNotNone(env._process.poll())
            self.assertFalse(Path(env._temporary.name).exists())


if __name__ == "__main__":
    unittest.main()
