"""Robot cache identity, integrity and session separation without a GPU service."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from controller.tools.manipulation import ExecutionConfig, prepare_robot, setup_manipulation
from controller.tools.manipulation.preparation import EXPORT_VERSION, export_robot
from manipulation_tools.contracts import Register, SceneRequest


class RobotPreparationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from byorobotsim.envs.task.robosuite.cube_stack import CubeStackTask
        task = CubeStackTask.__new__(CubeStackTask)
        cls.robot_path = task.ENV_ROOT / "setup/robosuite/robot.yaml"
        cls.mount_path = task.ENV_ROOT / "setup/robosuite/mount.yaml"
        robots, cls.workspace, mounts, poses = task.build_scene(
            robot_path=cls.robot_path, mount_path=cls.mount_path, workspace_seed=0)
        cls.robot = next(iter(robots.values()))
        cls.mounts = next(iter(mounts.values()))
        cls.initial = next(iter(poses.values())).positions_rad
        cls.gripper = Path(__file__).resolve().parents[1] / (
            "manipulation_tools/assets/grippers/gloria_m/registration.reference.json")

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def prepare(self, **kwargs):
        options = dict(robot=self.robot, mount={"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
                       initial_joints=self.initial, cache_dir=self.root, gripper_registration=self.gripper)
        return prepare_robot(**(options | kwargs))

    def test_cache_hit_and_placement_only_change_reuse_exports(self):
        first = self.prepare()
        with patch("controller.tools.manipulation.preparation.export_robot") as export:
            second = self.prepare()
            moved = self.prepare(mount={"position": [1, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]})
        export.assert_not_called()
        self.assertEqual(first, second)
        self.assertEqual(first.directory, moved.directory)
        self.assertNotEqual(first.placement_directory, moved.placement_directory)
        self.assertEqual(moved.world_from_base["position"], [1, 0, 0])
        Register.model_validate(first.registration)
        self.assertEqual(json.loads((first.directory / "registration.json").read_text())["asset_root"], ".")
        self.assertNotIn("kinematics_id", first.metadata)

    def test_repairs_missing_mesh_and_corrupt_metadata(self):
        first = self.prepare()
        mesh = next((first.directory / "meshes").glob("*.obj"))
        original = mesh.read_bytes()
        mesh.unlink()
        with patch("controller.tools.manipulation.preparation.export_robot", wraps=export_robot) as export:
            self.assertEqual(self.prepare(), first)
            export.assert_called_once()
        self.assertEqual(mesh.read_bytes(), original)
        metadata = first.directory / "manipulation-metadata.json"
        metadata.write_text("broken")
        self.prepare()
        self.assertEqual(json.loads(metadata.read_text())["gripper_id"], "gloria_m")

    def test_concurrent_writers_publish_one_complete_export(self):
        with patch("controller.tools.manipulation.preparation.export_robot", wraps=export_robot) as export:
            with ThreadPoolExecutor(max_workers=2) as pool:
                results = list(pool.map(lambda _: self.prepare(), range(2)))
            export.assert_called_once()
        self.assertEqual(results[0], results[1])
        self.assertTrue((results[0].directory / "manifest.json").is_file())

    def test_failed_export_is_not_published(self):
        with patch("controller.tools.manipulation.preparation.export_robot", side_effect=RuntimeError("export failed")):
            with self.assertRaisesRegex(RuntimeError, "export failed"):
                self.prepare()
        self.assertFalse(list((self.root / "robots").glob("*/registration.json")))
        self.assertFalse(list((self.root / "robots").glob(".prepare-*")))
        self.assertTrue((self.prepare().directory / "manifest.json").is_file())

    def test_defaults_geometry_and_export_version_invalidate(self):
        first = self.prepare()
        active = first.registration["active_joints"][0]
        changed = self.prepare(initial_joints=dict(self.initial) | {active: self.initial[active] + 0.01})
        self.assertNotEqual(first.directory, changed.directory)
        changed_robot = replace(self.robot, excluded_collision_pairs=frozenset())
        self.assertNotEqual(first.directory, self.prepare(robot=changed_robot).directory)
        with patch("controller.tools.manipulation.preparation.EXPORT_VERSION", EXPORT_VERSION + 1):
            self.assertNotEqual(first.directory, self.prepare().directory)

    def test_collision_meshes_match_simulator_hulls_without_changing_visuals(self):
        prepared = self.prepare()
        xml = ET.parse(prepared.directory / "robot.urdf")
        for link in self.robot.links:
            node = xml.find(f"link[@name='{link.id}']")
            for collision in link.collisions:
                if collision.shape != "mesh":
                    continue
                filename = node.find(f"collision[@name='{collision.id}']/geometry/mesh").get("filename")
                actual = trimesh.load(prepared.directory / filename, force="mesh")
                source = self.robot.meshes[collision.mesh]
                expected = trimesh.Trimesh(source.vertices, source.faces, process=False).convex_hull
                self.assertTrue(actual.is_watertight)
                self.assertTrue(actual.is_convex)
                self.assertGreater(actual.volume, 0)
                np.testing.assert_allclose(actual.bounds, expected.bounds, atol=1e-7)
                self.assertAlmostEqual(actual.volume, expected.volume, places=8)
                visual = trimesh.load(prepared.directory / "meshes" / f"{collision.mesh}.obj", force="mesh",
                                      process=False)
                np.testing.assert_allclose(visual.vertices, source.vertices, atol=1e-7)

    def test_yaml_resolution_matches_resolved_inputs(self):
        direct = self.prepare(mount=self.mounts, workspace=self.workspace)
        from_yaml = self.prepare(robot=self.robot_path, mount=self.mount_path,
                                 workspace=self.workspace, initial_joints=None)
        self.assertEqual(direct, from_yaml)
        with self.assertRaisesRegex(ValueError, "requires workspace"):
            self.prepare(robot=self.robot_path, mount=self.mount_path)

    def test_session_settings_do_not_modify_cache(self):
        prepared = self.prepare()
        before = {path: path.read_bytes() for path in self.root.rglob("*") if path.is_file()}
        client = Mock()
        client.register.side_effect = lambda **spec: (
            Register.model_validate(spec) and {"kinematics_id": "registered"})
        client.scene.side_effect = lambda **spec: (
            SceneRequest.model_validate(spec) and {"scene_id": "scene-" + spec["session_id"]})
        with patch("controller.tools.manipulation.setup.create_manipulation_registry") as registry:
            setup_manipulation(prepared=prepared, client=client, scene=[],
                               server_url="http://localhost:9999", execution=ExecutionConfig(chunks=32, seed=42))
            first = registry.call_args.args[0]
            setup_manipulation(prepared=prepared, client=client, scene=[], execution=ExecutionConfig(chunks=64))
            second = registry.call_args.args[0]
        self.assertEqual(first.kinematics_id, "registered")
        self.assertEqual(first.server_url, "http://localhost:9999")
        self.assertEqual(first.chunks, 32)
        self.assertEqual(first.seed, 42)
        self.assertIsNone(second.seed)
        self.assertEqual(second.chunks, 64)
        self.assertNotEqual(first.session_id, second.session_id)
        self.assertNotEqual(first.scene_id, second.scene_id)
        self.assertEqual(client.wait_ready.call_count, 2)
        self.assertEqual(before, {path: path.read_bytes() for path in self.root.rglob("*") if path.is_file()})

    def test_invalid_execution_does_not_register(self):
        client = Mock()
        with self.assertRaises(ValueError):
            setup_manipulation(prepared=self.prepare(), client=client, execution=ExecutionConfig(chunks=0))
        client.register.assert_not_called()

    def test_piper_exports_canonical_frame_and_locks_both_jaws(self):
        """Keep learned grasp frames and exported physical kinematics aligned."""
        from byorobotsim.sim.core import CompositeRobot, RobotSpec
        from controller.tools.manipulation.grippers import gripper_tool_link
        import yourdfpy
        import yaml

        document = yaml.safe_load(self.robot_path.read_text())
        for module in document["modules"]:
            if module["type"] == "gripper":
                module["profile"] = "piper_hand"
        spec = RobotSpec.from_spec("piper_test", document)
        robot = CompositeRobot.from_spec(spec)
        prepared = self.prepare(robot=robot, initial_joints=spec.initial_pose_rad,
                                gripper_registration=None)
        gripper, control = next(iter(robot.gripper_controls.items()))
        registration = prepared.registration
        self.assertEqual(registration["gripper_id"], "piper_hand")
        self.assertEqual(registration["locked_joints"], dict(control.open_targets))
        self.assertEqual(registration["tool_link"], gripper_tool_link(robot, gripper))
        self.assertEqual(registration["tool_from_grasp"]["position"], [0, 0, 0])
        self.assertEqual(registration["tool_from_grasp"]["quaternion_wxyz"], [1, 0, 0, 0])
        self.assertEqual(prepared.metadata["grasp_contact_center"], [0, 0, 0.105])
        self.assertAlmostEqual(prepared.metadata["grasp_max_width"], 0.065)
        exported = yourdfpy.URDF.load(str(prepared.directory / "robot.urdf"), load_meshes=False)
        joints = registration["default_joints"] | registration["locked_joints"]
        exported.update_cfg(joints)
        from byorobotsim.sim.core import JointPose
        poses = robot.forward_kinematics(JointPose(joints))
        tool = poses[registration["tool_link"]]
        from scipy.spatial.transform import Rotation
        p, q = tool
        expected = np.eye(4)
        expected[:3, 3] = p
        expected[:3, :3] = Rotation.from_quat([*q[1:], q[0]]).as_matrix()
        np.testing.assert_allclose(exported.get_transform(registration["tool_link"]), expected, atol=1e-7)
        client = Mock()
        client.register.return_value = {"kinematics_id": "piper"}
        with patch("controller.tools.manipulation.setup.create_manipulation_registry") as registry:
            setup_manipulation(prepared=prepared, client=client)
        self.assertEqual(registry.call_args.args[0].gripper_id, "piper_hand")


if __name__ == "__main__":
    unittest.main()
