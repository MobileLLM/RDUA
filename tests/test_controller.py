"""Verify observation-only policies and physical-to-normalized action conversion."""

from __future__ import annotations

import unittest

import numpy as np

from controller.base import BaseController


def context():
    return {
        "task_id": "open_door",
        "control_timestep": 0.05,
        "joint_ids": ["wall_joint", "elbow_joint", "door_joint"],
        "actions": {
            "closer": {
                "ids": ["elbow_joint", "wall_joint"],
                "low": [-1.0, -1.0],
                "high": [1.0, 1.0],
                "dtype": "float32",
                "joint_target_ranges": {
                    "wall_joint": [-np.pi, np.pi],
                    "elbow_joint": [-np.pi, np.pi],
                },
            },
        },
    }


class HoldController(BaseController):
    def control(self, obs):
        positions = dict(zip(self.context["joint_ids"], obs["joint_position"]))
        return self.joint_targets_to_action(positions)


class ControllerTests(unittest.TestCase):
    def test_requires_observation_policy(self):
        with self.assertRaises(TypeError):
            BaseController(context())

    def test_conversion_uses_declared_order_and_physical_ranges(self):
        metadata = context()
        metadata["actions"]["closer"]["joint_target_ranges"]["elbow_joint"] = [
            -2.0,
            4.0,
        ]
        policy = HoldController(metadata)
        action = policy.joint_targets_to_action(
            {"wall_joint": np.pi / 2, "elbow_joint": 1.0}
        )
        np.testing.assert_allclose(action["closer"], [0.0, 0.5])
        self.assertEqual(action["closer"].dtype, np.float32)

    def test_metadata_is_copied_and_targets_are_bounded(self):
        metadata = context()
        policy = HoldController(metadata)
        metadata["actions"]["closer"]["ids"].clear()
        action = policy.joint_targets_to_action(
            {"wall_joint": -100, "elbow_joint": 100}
        )
        np.testing.assert_array_equal(action["closer"], [1, -1])

    def test_nonfinite_and_missing_targets_fail(self):
        policy = HoldController(context())
        for value in (float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                policy.joint_targets_to_action({"wall_joint": 0, "elbow_joint": value})
        with self.assertRaises(KeyError):
            policy.joint_targets_to_action({"wall_joint": 0})

    def test_logical_grippers_are_not_treated_as_joint_angles(self):
        metadata = context()
        del metadata["actions"]["closer"]["joint_target_ranges"]["elbow_joint"]
        with self.assertRaisesRegex(ValueError, "not a direct physical joint"):
            HoldController(metadata).joint_targets_to_action(
                {"wall_joint": 0, "elbow_joint": 0}
            )


if __name__ == "__main__":
    unittest.main()
