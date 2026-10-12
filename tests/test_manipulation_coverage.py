"""Reject incomplete scene collision coverage before starting model control."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from controller.tools.manipulation import setup_manipulation
from manipulation_tools.client import Result


class CoverageTests(unittest.TestCase):
    def test_setup_reports_missing_collision_links(self):
        identity = {'position': [0, 0, 0], 'quaternion_wxyz': [1, 0, 0, 0]}
        prepared = SimpleNamespace(
            metadata={'gripper_id': 'franka_panda', 'joint_map': {'joint': 'joint'},
                      'tool_from_grasp': identity},
            world_from_base=identity, registration={},
        )
        client = Mock()
        client.register.return_value = {'kinematics_id': 'robot'}
        client.wait_ready.return_value = Result('request', {}, {
            'collision_ready': False, 'collision_geometry': {'missing_links': ['finger_pad']},
        })
        with self.assertRaisesRegex(RuntimeError, 'finger_pad'):
            setup_manipulation(prepared=prepared, scene=[], client=client)
        client.scene.assert_not_called()
