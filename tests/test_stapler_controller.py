"""Controller boundary, trajectory execution, and failure handling checks."""

import unittest
from unittest.mock import Mock

import numpy as np

from controller.experiments.put_stapler_to_middle_drawer import Controller, pose
from manipulation_tools.client import Result


class StaplerControllerTests(unittest.TestCase):
    def setUp(self):
        self.context = {
            "server_url": "http://127.0.0.1:18765", "active_joints": ["shoulder"],
            "joint_ids": ["shoulder"], "kinematics_id": "test", "control_timestep": 0.05,
            "actions": {"assistant": {
                "ids": ["shoulder", "hand"], "low": [-1.0, -1.0], "high": [1.0, 1.0],
                "dtype": "float32", "joint_target_ranges": {"shoulder": [-2.0, 2.0]},
            }},
        }
        self.controller = Controller(self.context)
        self.controller.client = Mock()
        self.observation = {
            "joint_position": np.array([0.0]),
            "privileged_obs": {"object_position_m": [0.0, 0.0, 0.75], "goal_position_m": [0.8, 0.0, 0.38]},
            "manipulation_obs": {
                "tool_pose": pose([0.0, 0.0, 0.0], np.eye(3)),
                "base_pose": pose([0.0, 0.0, 0.0], np.eye(3)), "handle_position": [0.8, -0.26, 0.475],
            },
        }

    def test_chunk_executes_once_and_replans_from_measured_joints(self):
        self.controller.client.trajectory.return_value = Result("test", {}, {
            "success": True, "action_chunk": [{"shoulder": 0.1}, {"shoulder": 0.2}], "truncated": True,
        })
        for expected in (0.1, 0.2):
            self.assertFalse(self.controller.move(self.observation, [0.5, 0.0, 0.0], np.eye(3)))
            self.assertEqual(self.controller.command["shoulder"], expected)
        self.assertEqual(self.controller.client.trajectory.call_count, 1)
        self.observation["joint_position"][:] = 0.17
        self.controller.move(self.observation, [0.5, 0.0, 0.0], np.eye(3))
        self.controller.move(self.observation, [0.5, 0.0, 0.0], np.eye(3))
        self.assertEqual(self.controller.client.trajectory.call_count, 2)
        self.assertEqual(self.controller.client.trajectory.call_args.kwargs["current_joints"], {"shoulder": 0.17})
        self.assertEqual(self.controller.client.trajectory.call_args.kwargs["control_frequency"], 20.0)

    def test_failed_plan_holds_measured_arm_and_records_error(self):
        self.controller.phase = "clear_desk"
        self.controller.command = {"shoulder": 1.0}
        self.controller.client.trajectory.return_value = Result("test", {}, {
            "success": False, "action_chunk": [], "truncated": False,
        })
        action = self.controller.control(self.observation)
        np.testing.assert_array_equal(action["assistant"], [0.0, -1.0])
        self.assertIn("Trajectory planning failed", self.controller.failed)
        self.assertFalse(self.controller.pending)

    def test_gripper_action_is_separate_from_physical_joint_targets(self):
        self.controller.command = {"shoulder": 1.0}
        self.controller.grip = 1.0
        np.testing.assert_array_equal(self.controller.action()["assistant"], [0.5, 1.0])
        self.controller.grip = -1.0
        np.testing.assert_array_equal(self.controller.action()["assistant"], [0.5, -1.0])

    def test_arrival_requires_measured_pose_after_chunk(self):
        self.controller.client.trajectory.return_value = Result("test", {}, {
            "success": True, "action_chunk": [{"shoulder": 0.0}], "truncated": False,
        })
        target = [0.2, 0.0, 0.0]
        self.assertFalse(self.controller.move(self.observation, target, np.eye(3)))
        self.assertFalse(self.controller.move(self.observation, target, np.eye(3)))
        self.observation["manipulation_obs"]["tool_pose"] = pose(target, np.eye(3))
        self.assertTrue(self.controller.move(self.observation, target, np.eye(3)))

    def test_learned_grasp_uses_gloria_tool_frame_and_ik(self):
        tool_from_grasp = np.array([
            [0.0, 0.0, 1.0, -0.1295],
            [0.0, -1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        self.controller.context["tool_from_grasp"] = tool_from_grasp
        self.observation["manipulation_obs"].update(
            stapler_points=[[0.0, 0.0, 0.0]] * 32,
            stapler_pose=pose([0.0, 0.0, 0.75], np.eye(3)),
        )
        self.controller.client.grasps.return_value = Result("grasp", {}, {"grasps": [{
            "pose": pose([0.0, 0.0, 0.14], np.diag([1.0, -1.0, -1.0])), "confidence": 0.9,
        }]})
        self.controller.client.ik.return_value = Result("ik", {}, {"solutions": [{"index": 0, "success": True}]})
        self.controller.select_grasp(self.observation)
        np.testing.assert_allclose(self.controller.grasp[:3, 3], [0.0, 0.0, 0.7605])
        np.testing.assert_allclose(self.controller.grasp[:3, 0], [0.0, 0.0, -1.0])
        self.assertEqual(self.controller.events[-1]["grasp_source"], "learned")
        self.controller.client.ik.assert_called_once()

    def test_handle_slip_releases_before_retry(self):
        self.controller.phase = "pull_drawer"
        self.controller.phase_steps = 25
        self.controller.grip = 1.0
        self.observation["manipulation_obs"]["handle_contact"] = False
        self.controller.control(self.observation)
        self.assertEqual(self.controller.phase, "recover_handle")
        self.assertEqual(self.controller.handle_attempt, 1)
        self.assertIsNone(self.controller.failed)
        action = self.controller.control(self.observation)
        self.assertEqual(float(action["assistant"][-1]), -1.0)
        self.controller.client.trajectory.assert_not_called()


if __name__ == "__main__":
    unittest.main()
