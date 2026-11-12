"""Check mounted-instance and yaw restrictions for submitted coding hardware."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

import yaml

from codesign.coding.services.hardware import HardwarePolicy


EXAMPLES = Path(__file__).resolve().parents[1] / "docs/coding/examples"


class CodingHardwareTests(unittest.TestCase):
    """Validate complete candidates before the simulation service writes artifacts."""

    def setUp(self):
        """Load the shared Franka configuration and two independent mount bindings."""
        self.robot = (EXAMPLES / "franka_robot.yaml").read_text()
        self.mount = yaml.safe_load((EXAMPLES / "two_frankas_mount.yaml").read_text())
        self.policy = HardwarePolicy("franka", "parallel_gripper")
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def test_franka_instances_share_hardware_and_keep_independent_mounts(self):
        """Accept one through eight instances without dropping per-instance settings."""
        template = self.mount["robots"]["franka_left"]
        for count in (1, 2, 8):
            with self.subTest(count=count):
                instances = {f"franka_{index}": deepcopy(template) for index in range(count)}
                for index, instance in enumerate(instances.values()):
                    instance["mounts"]["primary"]["mount_yaw"] = index * 0.25
                    instance["initial_pose_rad"]["panda_joint1"] = index * 0.1
                self.mount["robots"] = instances
                path = self.policy.write_candidate(
                    self.directory, {"robot.yaml": self.robot}, yaml.safe_dump(self.mount),
                )
                self.assertEqual(path, self.directory / "robot.yaml")
                self.assertEqual(path.read_text(), self.robot)
                saved = yaml.safe_load((self.directory / "mount.yaml").read_text())
                self.assertEqual(saved, self.mount)

    def test_ninth_franka_instance_is_rejected_before_writing(self):
        """Apply the same instance resource limit used for modular candidates."""
        template = self.mount["robots"]["franka_left"]
        self.mount["robots"] = {f"franka_{index}": deepcopy(template) for index in range(9)}
        with self.assertRaisesRegex(ValueError, "Too many mounted robot instances"):
            self.policy.write_candidate(self.directory, {"robot.yaml": self.robot}, yaml.safe_dump(self.mount))
        self.assertEqual(list(self.directory.iterdir()), [])

    def test_existing_candidates_without_yaw_remain_valid(self):
        """Keep both original hardware policies compatible with omitted yaw."""
        for kind, filename, mount_name in (("franka", "franka_robot.yaml", "franka_mount.yaml"),
                                           ("modular", "robot_1.yaml", "mount.yaml")):
            with self.subTest(kind=kind):
                mount = yaml.safe_load((EXAMPLES / mount_name).read_text())
                for instance in mount["robots"].values():
                    for binding in instance["mounts"].values():
                        binding.pop("mount_yaw", None)
                name = "robot.yaml" if kind == "franka" else filename
                path = HardwarePolicy(kind, "parallel_gripper").write_candidate(
                    self.directory, {name: (EXAMPLES / filename).read_text()}, yaml.safe_dump(mount),
                )
                self.assertEqual(path, self.directory / name)

    def test_modular_hardware_keys_support_single_file_compatibility_and_stems(self):
        """Accept both legacy shorthand and mapped filename keys for one file."""
        robot = (EXAMPLES / "robot_1.yaml").read_text()
        policy = HardwarePolicy("modular", "parallel_gripper")
        mount = yaml.safe_load((EXAMPLES / "mount.yaml").read_text())
        path = policy.write_candidate(self.directory, {"robot_1.yaml": robot}, yaml.safe_dump(mount))
        self.assertEqual(path, self.directory / "robot_1.yaml")

        mount["robots"]["robot"]["robot"] = "robot_1"
        path = policy.write_candidate(self.directory, {"robot_1.yaml": robot}, yaml.safe_dump(mount))
        self.assertEqual(path, {"robot_1": self.directory / "robot_1.yaml"})

    def test_every_franka_instance_requires_one_primary_base_mount(self):
        """Reject invalid later instances, rather than only validating the first."""
        for change in ("frame", "role", "extra_binding"):
            with self.subTest(change=change):
                mount = deepcopy(self.mount)
                bindings = mount["robots"]["franka_right"]["mounts"]
                if change == "frame":
                    bindings["primary"]["robot_frame"] = "tool"
                elif change == "role":
                    bindings["primary"]["role"] = "secondary"
                else:
                    bindings["extra"] = {**bindings["primary"], "role": "secondary"}
                with self.assertRaisesRegex(ValueError, "each Franka instance"):
                    self.policy.write_candidate(self.directory, {"robot.yaml": self.robot}, yaml.safe_dump(mount))
                self.assertEqual(list(self.directory.iterdir()), [])

    def test_modular_mounts_reject_yaw_even_with_named_frames_or_zero(self):
        """Reject yaw at schema or hardware validation before creating a live world."""
        robot = (EXAMPLES / "robot_1.yaml").read_text()
        policy = HardwarePolicy("modular", "parallel_gripper")
        for selector in ("robot_face", "robot_frame"):
            for yaw in (0.0, 1.0):
                with self.subTest(selector=selector, yaw=yaw):
                    mount = yaml.safe_load((EXAMPLES / "mount.yaml").read_text())
                    binding = mount["robots"]["robot"]["mounts"]["primary"]
                    binding.pop("robot_face")
                    binding[selector] = "base:-z" if selector == "robot_face" else "base"
                    binding["mount_yaw"] = yaw
                    with self.assertRaises(ValueError):
                        policy.write_candidate(self.directory, {"robot_1.yaml": robot}, yaml.safe_dump(mount))
                    self.assertEqual(list(self.directory.iterdir()), [])

    def test_invalid_franka_yaw_is_rejected_before_writing(self):
        """Require finite numeric radians and reject booleans, text, and null values."""
        for yaw in (True, "1.0", None, float("nan"), float("inf")):
            with self.subTest(yaw=yaw):
                self.mount["robots"]["franka_right"]["mounts"]["primary"]["mount_yaw"] = yaw
                with self.assertRaises(ValueError):
                    self.policy.write_candidate(self.directory, {"robot.yaml": self.robot}, yaml.safe_dump(self.mount))
                self.assertEqual(list(self.directory.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
