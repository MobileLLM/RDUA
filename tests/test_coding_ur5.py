"""Check the UR5 fixed-arm policy accepts only the installed source and tool joint."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

import yaml

from codesign.coding.services.hardware import HardwarePolicy


class CodingUR5Tests(unittest.TestCase):
    def test_installed_ur5_with_required_tool_and_mount_is_accepted(self):
        robot = yaml.safe_dump({
            "schema_version": "7.0",
            "id": "ur5_candidate",
            "source": {"embodiment": "ur5-wsg"},
            "end_effectors": [{
                "id": "end_effector",
                "profile": "parallel_gripper",
                "replace_joint": "ee_fixed_joint",
                "mount_pose": {
                    "position_m": [0.0, 0.0, 0.0],
                    "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
                },
            }],
            "frame_aliases": {"tool": "end_effector/tool0"},
        })
        mount = {
            "schema_version": "1.0",
            "robots": {"ur5": {
                "robot": "robot",
                "mounts": {"primary": {
                    "role": "primary", "robot_frame": "base", "mount": "m1",
                    "mount_yaw": 0.0,
                }},
                "initial_pose_rad": {"shoulder_pan_joint": 0.0},
            }},
        }
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            path = HardwarePolicy("ur5", "parallel_gripper").write_candidate(
                directory, {"robot.yaml": robot}, yaml.safe_dump(mount),
            )
            self.assertEqual(path, directory / "robot.yaml")
            self.assertEqual((directory / "mount.yaml").read_text(), yaml.safe_dump(mount))

    def test_ur5_rejects_other_embodiments_and_replacement_joints(self):
        robot = {
            "schema_version": "7.0", "id": "ur5_candidate",
            "source": {"embodiment": "ur5-wsg"},
            "end_effectors": [{
                "id": "end_effector", "profile": "parallel_gripper",
                "replace_joint": "ee_fixed_joint",
                "mount_pose": {"position_m": [0.0, 0.0, 0.0],
                               "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]},
            }],
        }
        mount = {
            "schema_version": "1.0",
            "robots": {"ur5": {"robot": "robot", "mounts": {"primary": {
                "role": "primary", "robot_frame": "base", "mount": "m1",
            }}}},
        }
        for change in ("source", "replace_joint"):
            with self.subTest(change=change), tempfile.TemporaryDirectory() as temporary:
                candidate = deepcopy(robot)
                if change == "source":
                    candidate["source"] = {"embodiment": "franka-panda"}
                else:
                    candidate["end_effectors"][0]["replace_joint"] = "wrist_3_link-tool0_fixed_joint"
                with self.assertRaises(ValueError):
                    HardwarePolicy("ur5", "parallel_gripper").write_candidate(
                        Path(temporary), {"robot.yaml": yaml.safe_dump(candidate)}, yaml.safe_dump(mount),
                    )
                self.assertEqual(list(Path(temporary).iterdir()), [])


if __name__ == "__main__":
    unittest.main()
