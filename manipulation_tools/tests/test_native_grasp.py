"""Verify native learned predictions survive the wire API unchanged."""
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    import torch
except ImportError:
    torch = None

from manipulation_tools.backends.native import NativeBackend
from manipulation_tools.contracts import Grasps, GraspResponse


@unittest.skipIf(torch is None, 'optional torch dependency is unavailable')
class NativeGraspTests(unittest.TestCase):
    def setUp(self):
        self.backend = NativeBackend(None, SimpleNamespace(sampler_cache=2), None)
        self.predicted = torch.eye(4).repeat(3, 1, 1)
        self.predicted[:, 0, 3] = torch.tensor([0., .01, .02])
        self.scores = torch.tensor([.9, .8, .7])
        self.sampler = Mock()
        self.sampler.run_inference.return_value = (self.predicted, self.scores)
        self.request = Grasps(gripper_id='gloria_m', points=[[0., 0., 0.]] * 32)

    def call(self):
        factory = Mock(return_value=self.sampler)
        with patch.dict(sys.modules, {
            'graspgenx.grasp_server': SimpleNamespace(GraspGenXSampler=factory),
        }):
            return self.backend.grasps(self.request)

    def test_supported_grippers_preserve_predicted_poses_scores_and_order(self):
        for name in ('gloria_m', 'franka_panda', 'piper_hand'):
            with self.subTest(gripper=name):
                self.request.gripper_id = name
                self.backend.samplers[name] = self.sampler
                result = self.call()
                rows = result['grasps']
                self.assertEqual(len(rows), 3)
                self.assertEqual([r['pose']['position'] for r in rows],
                                 self.predicted[:, :3, 3].tolist())
                self.assertEqual([r['confidence'] for r in rows], self.scores.tolist())
                for row in rows:
                    self.assertEqual(set(row), {'pose', 'confidence', 'collision_status'})
                    self.assertEqual(row['collision_status'], 'unchecked')
                response = GraspResponse.model_validate(result | {
                    'request_id': 'test', 'versions': {}, 'gripper_id': name,
                    'gripper_version': 'test',
                })
                self.assertEqual(response.model_dump(mode='json')['grasps'], rows)

    def test_no_candidates_returns_empty(self):
        self.backend.samplers['gloria_m'] = self.sampler
        self.sampler.run_inference.return_value = (torch.tensor([]), torch.tensor([]))
        self.assertEqual(self.call()['grasps'], [])

    def test_nonfinite_predictions_are_rejected(self):
        self.backend.samplers['gloria_m'] = self.sampler
        for poses, scores in ((self.predicted * float('nan'), self.scores),
                              (self.predicted, self.scores * float('inf'))):
            with self.subTest(scores=scores):
                self.sampler.run_inference.return_value = (poses, scores)
                with self.assertRaisesRegex(RuntimeError, 'nonfinite grasp inference'):
                    self.call()

    def test_sampler_creation_evicts_oldest_cache_entry(self):
        self.backend.cfg, self.backend.model = Mock(), Mock()
        self.backend.samplers['oldest'] = Mock()
        self.backend.samplers['recent'] = Mock()
        self.call()
        self.assertEqual(list(self.backend.samplers), ['recent', 'gloria_m'])


if __name__ == '__main__':
    unittest.main()
