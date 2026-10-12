"""Verify observation-only policies and physical-to-normalized action conversion."""

from __future__ import annotations

import copy
import importlib.util
from pathlib import Path
import unittest

import numpy as np

from controller.base import BaseController


ROOT = Path(__file__).resolve().parents[1]
CANDIDATE = ROOT / 'codesign/baseline/candidates/door_manipulation/layout01__style01/001'


def load_controller(path):
    spec = importlib.util.spec_from_file_location('test_policy', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Controller


def context():
    return {
        'task_id': 'open_door',
        'control_timestep': 0.05,
        'joint_ids': ['wall_joint', 'elbow_joint', 'door_joint'],
        'actions': {
            'closer': {
                'ids': ['elbow_joint', 'wall_joint'],
                'low': [-1.0, -1.0],
                'high': [1.0, 1.0],
                'dtype': 'float32',
                'joint_target_ranges': {
                    'wall_joint': [-np.pi, np.pi],
                    'elbow_joint': [-np.pi, np.pi],
                },
            },
        },
    }


class HoldController(BaseController):
    def control(self, obs):
        positions = dict(zip(self.context['joint_ids'], obs['joint_position']))
        return self.joint_targets_to_action(positions)


class ControllerTests(unittest.TestCase):
    def test_requires_observation_policy(self):
        with self.assertRaises(TypeError):
            BaseController(context())

    def test_conversion_uses_declared_order_and_physical_ranges(self):
        metadata = context()
        metadata['actions']['closer']['joint_target_ranges']['elbow_joint'] = [-2.0, 4.0]
        policy = HoldController(metadata)
        action = policy.joint_targets_to_action({'wall_joint': np.pi / 2, 'elbow_joint': 1.0})
        np.testing.assert_allclose(action['closer'], [0.0, 0.5])
        self.assertEqual(action['closer'].dtype, np.float32)

    def test_metadata_is_copied_and_targets_are_bounded(self):
        metadata = context()
        policy = HoldController(metadata)
        metadata['actions']['closer']['ids'].clear()
        action = policy.joint_targets_to_action({'wall_joint': -100, 'elbow_joint': 100})
        np.testing.assert_array_equal(action['closer'], [1, -1])

    def test_nonfinite_and_missing_targets_fail(self):
        policy = HoldController(context())
        for value in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                policy.joint_targets_to_action({'wall_joint': 0, 'elbow_joint': value})
        with self.assertRaises(KeyError):
            policy.joint_targets_to_action({'wall_joint': 0})

    def test_logical_grippers_are_not_treated_as_joint_angles(self):
        metadata = context()
        del metadata['actions']['closer']['joint_target_ranges']['elbow_joint']
        with self.assertRaisesRegex(ValueError, 'not a direct physical joint'):
            HoldController(metadata).joint_targets_to_action({'wall_joint': 0, 'elbow_joint': 0})

    def test_smoke_policy_holds_nonzero_physical_pose(self):
        policy = load_controller(ROOT / 'tests/hold_controller.py')(context())
        action = policy.control({'joint_position': [np.pi / 2, -np.pi / 2, 0]})
        np.testing.assert_allclose(action['closer'], [-0.5, 0.5])

    def test_each_door_policy_works_with_only_plain_context_and_observations(self):
        for task, target in [('open_door', 100), ('close_door', 0), ('open_door_halfway', 50)]:
            with self.subTest(task=task):
                metadata = context()
                metadata['task_id'] = task
                policy = load_controller(CANDIDATE / 'tasks' / task / 'controller.py')(metadata)
                obs = {'privileged_obs': {'door_open_percent': [25.0], 'door_target_percent': [target]}}
                original = copy.deepcopy(obs)
                action = policy.control(obs)
                self.assertEqual(obs, original)
                self.assertEqual(set(action), {'closer'})
                self.assertEqual(action['closer'].shape, (2,))
                self.assertTrue(np.isfinite(action['closer']).all())
                self.assertTrue((np.abs(action['closer']) <= 1).all())
                obs['privileged_obs']['door_open_percent'] = [75.0]
                self.assertFalse(np.array_equal(action['closer'], policy.control(obs)['closer']))

    def test_task_controller_rejects_wrong_task_and_missing_observation(self):
        policy_class = load_controller(CANDIDATE / 'tasks/close_door/controller.py')
        with self.assertRaises(ValueError):
            policy_class(context())
        policy = load_controller(CANDIDATE / 'tasks/open_door/controller.py')(context())
        with self.assertRaises(KeyError):
            policy.control({'joint_position': [0, 0, 0]})
        with self.assertRaises(ValueError):
            policy.control({'privileged_obs': {'door_open_percent': [0], 'door_target_percent': [0]}})


if __name__ == '__main__':
    unittest.main()
