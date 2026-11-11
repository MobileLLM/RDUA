"""Check rigid Franka supports, host policy boundaries, and submission integration."""

from __future__ import annotations

from copy import deepcopy
import math
from pathlib import Path
import shutil
import tempfile
import unittest

import numpy as np
import yaml

from byorobotsim.sim.core.base_structure import BaseStructureSpec
from byorobotsim.sim.core.embodiment import compose_embodiment, load_embodiment
from byorobotsim.sim.core.faces import RobotFace
from byorobotsim.sim.core.mount import _calculate_root_pose
from byorobotsim.sim.core.robot import CompositeRobot, JointPose
from byorobotsim.sim.core.spatial import compose_transform, quat_from_axis_angle, rotate_vec
from byorobotsim.sim.core.workspace import WorkspaceFrame

from codesign.coding.config import RunConfig
from codesign.coding.evaluation import Evaluator
from codesign.coding.sandbox import Sandbox
from codesign.coding.services.hardware import HardwarePolicy
from codesign.coding.task_suite import TaskSuite


EXAMPLES = Path(__file__).resolve().parents[1] / "docs/coding/examples"


class AdaptiveFrankaPolicyTests(unittest.TestCase):
    """Reject unsupported hardware before any candidate files are written."""

    def setUp(self):
        """Load an independent example candidate for every policy check."""
        self.robot = yaml.safe_load((EXAMPLES / "adaptive_franka_robot.yaml").read_text())
        self.mount = yaml.safe_load((EXAMPLES / "adaptive_franka_mount.yaml").read_text())
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def write(self, kind="adaptive-franka"):
        """Submit the current documents through the real host policy."""
        return HardwarePolicy(kind, "parallel_gripper").write_candidate(
            self.directory, {"robot.yaml": yaml.safe_dump(self.robot)}, yaml.safe_dump(self.mount),
        )

    def test_franka_rejects_base_structure_even_when_empty(self):
        """Presence of the extension must never be allowed by the fixed policy."""
        for structure in (deepcopy(self.robot["base_structure"]), {}, None, False):
            with self.subTest(structure=structure):
                self.robot["base_structure"] = structure
                with self.assertRaises(ValueError):
                    self.write("franka")
                self.assertEqual(list(self.directory.iterdir()), [])

    def test_adaptive_franka_accepts_direct_mounting_without_structure(self):
        """Allow ordinary Franka placement without adding a placeholder support."""
        del self.robot["base_structure"]
        template = self.mount["robots"]["franka"]
        template["mounts"]["primary"]["robot_frame"] = "base"
        for count in (1, 2, 8):
            with self.subTest(count=count):
                self.mount["robots"] = {f"franka_{index}": deepcopy(template) for index in range(count)}
                for index, instance in enumerate(self.mount["robots"].values()):
                    instance["mounts"]["primary"]["mount_yaw"] = index * 0.25
                self.assertEqual(self.write(), self.directory / "robot.yaml")
                self.assertEqual(yaml.safe_load((self.directory / "robot.yaml").read_text()), self.robot)
                self.assertEqual(yaml.safe_load((self.directory / "mount.yaml").read_text()), self.mount)

    def test_adaptive_franka_without_structure_requires_primary_base_mount(self):
        """Reject support frames and other invalid mounts when support is omitted."""
        del self.robot["base_structure"]
        original = deepcopy(self.mount)
        for change in ("support_frame", "tool_frame", "role", "extra_binding"):
            with self.subTest(change=change):
                self.mount = deepcopy(original)
                bindings = self.mount["robots"]["franka"]["mounts"]
                binding = bindings["primary"]
                binding["robot_frame"] = "base"
                if change == "support_frame":
                    binding["robot_frame"] = "base_structure/pedestal:-z"
                elif change == "tool_frame":
                    binding["robot_frame"] = "tool"
                elif change == "role":
                    binding["role"] = "secondary"
                else:
                    bindings["extra"] = {**binding, "role": "secondary"}
                with self.assertRaisesRegex(ValueError, "its base frame"):
                    self.write()
                self.assertEqual(list(self.directory.iterdir()), [])

    def test_adaptive_franka_rejects_empty_optional_structure(self):
        """An omitted support is valid, but a present support must be well formed."""
        for structure in ({}, None, False):
            with self.subTest(structure=structure):
                self.robot["base_structure"] = structure
                with self.assertRaises(ValueError):
                    self.write()
                self.assertEqual(list(self.directory.iterdir()), [])

    def test_adaptive_franka_accepts_eight_instances_with_independent_yaw(self):
        """Share the support hardware while retaining per-instance placements."""
        template = self.mount["robots"]["franka"]
        self.mount["robots"] = {f"franka_{index}": deepcopy(template) for index in range(8)}
        for index, instance in enumerate(self.mount["robots"].values()):
            instance["mounts"]["primary"]["mount_yaw"] = index * 0.25
        self.assertEqual(self.write(), self.directory / "robot.yaml")
        self.assertEqual(yaml.safe_load((self.directory / "mount.yaml").read_text()), self.mount)

    def test_primary_mount_requires_a_free_root_face(self):
        """Reject bypasses through Franka, another block, occupied faces, or aliases."""
        for frame in ("base", "base_structure/seat:-z", "base_structure/pedestal:+z",
                      "base_structure/pedestal:unknown", "tool"):
            with self.subTest(frame=frame):
                self.mount["robots"]["franka"]["mounts"]["primary"]["robot_frame"] = frame
                with self.assertRaisesRegex(ValueError, "unused base_structure root face"):
                    self.write()
                self.assertEqual(list(self.directory.iterdir()), [])

    def test_invalid_structures_and_sources_are_rejected(self):
        """Enforce rigid topology, resource limits, valid ports, and the installed arm."""
        original = deepcopy(self.robot)
        changes = (
            lambda robot: robot["base_structure"]["modules"][0].update(type="joint"),
            lambda robot: robot["base_structure"]["modules"][0].update(size_units=[101, 1, 1]),
            lambda robot: robot["base_structure"]["modules"].append({"id": "loose", "type": "arm", "size_units": [1, 1, 1]}),
            lambda robot: robot["base_structure"]["modules"].append(deepcopy(robot["base_structure"]["modules"][0])),
            lambda robot: robot["base_structure"]["robot_attachment"].update(structure_face="beam:-z"),
            lambda robot: robot["base_structure"]["robot_attachment"].update(structure_face="missing:+z"),
            lambda robot: robot["base_structure"]["robot_attachment"].update(robot_frame="tool"),
            lambda robot: robot["base_structure"]["robot_attachment"].update(mount_yaw=float("nan")),
            lambda robot: robot["base_structure"]["robot_attachment"].update(position_m=[1, 0, 0]),
            lambda robot: robot["source"].update(embodiment="other-arm"),
            lambda robot: robot["end_effectors"][0].update(profile="driller"),
            lambda robot: robot["end_effectors"][0].update(replace_joint="panda_joint1"),
        )
        for index, change in enumerate(changes):
            with self.subTest(change=index):
                self.robot = deepcopy(original)
                change(self.robot)
                with self.assertRaises(ValueError):
                    self.write()
                self.assertEqual(list(self.directory.iterdir()), [])


class AdaptiveFrankaCompositionTests(unittest.TestCase):
    """Check real physical geometry and the existing imported-robot control contract."""

    @classmethod
    def setUpClass(cls):
        """Load the installed Franka and composed example once."""
        cls.source = load_embodiment("franka-panda")
        cls.document = yaml.safe_load((EXAMPLES / "adaptive_franka_robot.yaml").read_text())
        cls.mobile = compose_embodiment(cls.source, cls.document)

    def test_support_repositions_an_unchanged_franka(self):
        """Real blocks add fixed links without changing surviving arm or tool controls."""
        direct = deepcopy(self.document)
        del direct["base_structure"]
        fixed = compose_embodiment(self.source, direct)
        robot = self.mobile.robot
        self.assertEqual(robot.root_link, "base_structure__pedestal")
        self.assertIsNone(robot.voxel)
        self.assertEqual(robot.gripper_controls, fixed.robot.gripper_controls)
        self.assertEqual(self.mobile.initial_pose_rad, fixed.initial_pose_rad)
        self.assertEqual({joint.id: joint for joint in robot.joints if joint.type != "fixed"},
                         {joint.id: joint for joint in fixed.robot.joints if joint.type != "fixed"})
        for link in fixed.robot.links:
            self.assertEqual(next(item for item in robot.links if item.id == link.id), link)
        support = [link for link in robot.links if link.id.startswith("base_structure__")]
        self.assertEqual(len(support), 3)
        self.assertTrue(all(link.collisions and link.inertial.mass_kg > 0 for link in support))
        poses = robot.forward_kinematics(JointPose(self.mobile.initial_pose_rad))
        np.testing.assert_allclose(poses["panda_link0"][0], [0.336, 0, 0.294], atol=1e-9)
        self.assertEqual(robot.mount_frames["base"].parent_link_id, "panda_link0")

    def test_example_reset_poses_clear_the_support(self):
        """Keep the Franka base and folded arm clear of non-adjacent support blocks."""
        for yaw in (0.0, 2.5):
            with self.subTest(yaw=yaw):
                pose = JointPose(dict(self.mobile.initial_pose_rad, panda_joint1=yaw))
                self.mobile.robot.require_collision_free(pose)

    def test_attachment_aligns_contact_origins_and_opposes_normals(self):
        """Handle side mounting and twist using the imported root's actual base frame."""
        for face in ("+z", "+x", "-y"):
            for yaw in (0, math.pi / 2):
                with self.subTest(face=face, yaw=yaw):
                    document = deepcopy(self.document)
                    document["base_structure"]["robot_attachment"].update(
                        structure_face=f"seat:{face}", mount_yaw=yaw,
                    )
                    robot = compose_embodiment(self.source, document).robot
                    poses = robot.forward_kinematics(JointPose(self.mobile.initial_pose_rad))
                    support = CompositeRobot.from_voxel(BaseStructureSpec.from_document(document["base_structure"]).voxel)
                    position = support.mount_face_position(RobotFace("seat", face))
                    support_face = support.voxel.module_faces("seat")[face]
                    parent = compose_transform(*poses["base_structure__seat"], position, support_face.local_quat)
                    child = compose_transform(*poses["panda_link0"], *robot.mount_frames["base"].local_pose)
                    np.testing.assert_allclose(parent[0], child[0], atol=1e-9)
                    np.testing.assert_allclose(rotate_vec(parent[1], (0, 0, 1)),
                                               -np.array(rotate_vec(child[1], (0, 0, 1))), atol=1e-9)

    def test_workspace_mount_aligns_on_floor_wall_and_ceiling_with_yaw(self):
        """Keep contact at the authored workspace mount for every support orientation."""
        face = self.mobile.robot.mount_frames["base_structure/pedestal:-z"]
        for angle in (0, math.pi / 2, math.pi):
            for yaw in (0, 0.75):
                with self.subTest(angle=angle, yaw=yaw):
                    surface = WorkspaceFrame(None, local_pose=((1, 2, 3), quat_from_axis_angle((1, 0, 0), angle)))
                    root = _calculate_root_pose(surface, face, twist_rad=yaw)
                    contact = compose_transform(*root, *face.local_pose)
                    np.testing.assert_allclose(contact[0], surface.local_pose[0], atol=1e-9)
                    np.testing.assert_allclose(rotate_vec(contact[1], (0, 0, 1)),
                                               -np.array(rotate_vec(surface.local_pose[1], (0, 0, 1))), atol=1e-9)


class AdaptiveFrankaPipelineTests(unittest.TestCase):
    """Exercise selected skill export and the same validation used in final scoring."""

    def test_export_and_freeze_use_the_selected_hardware_policy(self):
        """Freeze direct or supported mobile hardware; reject supports under fixed Franka."""
        with tempfile.TemporaryDirectory() as temporary:
            for kind, with_support in (("adaptive-franka", True), ("adaptive-franka", False), ("franka", True)):
                with self.subTest(kind=kind, with_support=with_support):
                    config = RunConfig(
                        suite="suite01-easy-1", layout="layout01", style="style01", model="unused",
                        output=Path(temporary) / f"{kind}-{with_support}", robot_kind=kind,
                    )
                    with Sandbox(config.sandbox_dir) as sandbox:
                        suite = TaskSuite(config, sandbox)
                        skill = sandbox.public / f".agents/skills/deploy-{kind}/SKILL.md"
                        self.assertTrue(skill.is_file())
                        self.assertTrue((sandbox.public / "embodiments/arms/franka-panda/panda.urdf").is_file())
                        for filename in ("AGENTS.md", "AGENTS-zh.md"):
                            self.assertIn(f"deploy-{kind}/SKILL.md", (sandbox.work / filename).read_text())
                        design = sandbox.work / "design"
                        robot = yaml.safe_load((EXAMPLES / "adaptive_franka_robot.yaml").read_text())
                        mount = yaml.safe_load((EXAMPLES / "adaptive_franka_mount.yaml").read_text())
                        if not with_support:
                            del robot["base_structure"]
                            mount["robots"]["franka"]["mounts"]["primary"]["robot_frame"] = "base"
                        (design / "robot.yaml").write_text(yaml.safe_dump(robot))
                        (design / "mount.yaml").write_text(yaml.safe_dump(mount))
                        (design / "controllers").mkdir()
                        for task in suite.tasks:
                            shutil.copyfile(EXAMPLES / "hold_controller.py", design / f"controllers/{task}.py")
                        evaluator = Evaluator(config, suite)
                        if kind == "adaptive-franka":
                            hashes = evaluator._freeze_submission()
                            self.assertIn("robot.yaml", hashes)
                            self.assertEqual(yaml.safe_load((config.result_dir / "robot.yaml").read_text()),
                                             robot)
                            self.assertEqual(yaml.safe_load((config.result_dir / "mount.yaml").read_text()), mount)
                            self.assertIn("module_cost", evaluator._empty_episode(suite.tasks[0], 100, "not_scored"))
                        else:
                            with self.assertRaisesRegex(ValueError, "does not allow base_structure"):
                                evaluator._freeze_submission()
                            self.assertEqual(list(config.result_dir.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
