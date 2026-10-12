"""CPU-only viewer checks; visualization dependencies are optional."""
import importlib.util
from pathlib import Path
import sys
import unittest


AVAILABLE = all(importlib.util.find_spec(name) for name in ('viser', 'yourdfpy', 'yaml'))
ROOT = Path(__file__).resolve().parents[2]


@unittest.skipUnless(AVAILABLE, 'requires the visualization extra')
class FrankaViewerTests(unittest.TestCase):
    def setUp(self):
        import yaml
        path = ROOT/'manipulation_tools/examples/franka_viewer.py'
        spec = importlib.util.spec_from_file_location('franka_viewer_test_module', path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        self.addCleanup(sys.modules.pop, spec.name, None)
        spec.loader.exec_module(module)
        self.Step = module.Step
        self.spec = yaml.safe_load(path.with_name('franka.yaml').read_text())
        self.base = {'position': [1., .2, .1], 'quaternion_wxyz': [2**-.5, 0., 0., 2**-.5]}
        self.goal = {'position': [1., .6, .5], 'quaternion_wxyz': self.base['quaternion_wxyz']}
        self.viewer = module.FrankaViewer(path.with_name('franka.urdf'), self.spec, self.base, self.goal, port=0)
        self.addCleanup(self.viewer.server.stop)

    def test_blocked_result_and_reset_are_independent(self):
        result = {'solutions': [{'success': False, 'joints': None, 'collision_status': 'no_valid_solution'}]}
        self.viewer.add_ik('Blocked', result, 'Blocked target', blocked=True)
        self.assertTrue(self.viewer.block.visible)
        self.assertIn('starting pose', self.viewer.details.content)
        self.viewer.add_step(self.Step('Reset', 'Scene omitted'))
        self.assertFalse(self.viewer.block.visible)
        self.viewer.move(-1)
        self.assertTrue(self.viewer.block.visible)
        self.assertFalse(self.viewer.follow.value)
        self.viewer.move(-1)
        self.assertFalse(self.viewer.target.visible)
        self.assertTrue(self.viewer.previous.disabled)

    def test_trajectory_targets_and_obstacles_are_stage_specific(self):
        obstacles = [{'name': 'block', 'kind': 'box', 'dimensions': [.1]*3,
            'pose': {'position': [1., .4, .3]}}]
        result = {'success': True, 'action_chunk': [self.spec['default_joints']],
            'control_frequency': 10., 'max_joint_angle_target_change': 2., 'truncated': True}
        self.viewer.add_trajectory('Plan', result, obstacles)
        self.assertEqual(len(self.viewer.obstacle_handles), 1)
        self.assertIn('0.10s', self.viewer.details.content)
        self.viewer.move(-1)
        self.assertEqual(self.viewer.obstacle_handles, [])
        self.viewer.move(1)
        self.assertEqual(len(self.viewer.obstacle_handles), 1)
        self.viewer.follow.value = True
        self.viewer.add_trajectory('Failed', result | {'success': False, 'action_chunk': []}, obstacles)
        self.assertIn('No collision-free trajectory', self.viewer.details.content)

    def test_grasp_selection_uses_returned_world_tool_and_empty_results(self):
        import numpy as np
        pairs = []
        for x in (.8, .9):
            pairs.append({'score': x, 'ik': {'joints': self.spec['default_joints']},
                'world_tool': {'position': [x, .5, .4], 'quaternion_wxyz': [1., 0., 0., 0.]},
                'grasp': {'confidence': .7, 'pose': {'position': [.01, .02, .03], 'quaternion_wxyz': [1., 0., 0., 0.]}}})
        self.viewer.add_reachable({'pairs': pairs, 'generated': 2, 'rejections': {}}, [[0., 0., 0.]], self.goal)
        self.viewer.candidate.value = self.viewer.candidate.options[-1]
        self.viewer.show()
        np.testing.assert_allclose(self.viewer.target.position, [.9, .5, .4])
        np.testing.assert_allclose(self.viewer.grasp.position, [.01, .02, .03])
        np.testing.assert_allclose(self.viewer.object.wxyz, self.goal['quaternion_wxyz'])
        self.assertTrue(self.viewer.grasp.visible)
        self.viewer.add_reachable({'pairs': [], 'generated': 0, 'rejections': {}}, [[0., 0., 0.]], self.goal)
        self.assertFalse(self.viewer.candidate.visible)
        self.assertFalse(self.viewer.grasp.visible)
        self.assertFalse(self.viewer.target.visible)
        self.assertIn('No reachable grasp', self.viewer.details.content)


if __name__ == '__main__':
    unittest.main()
