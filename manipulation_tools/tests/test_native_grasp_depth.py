"""Verify calibrated learned poses, rescoring and rejection survive the wire API."""
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import torch

from manipulation_tools.backends.native import NativeBackend
from manipulation_tools.backends import grasp_depth
from manipulation_tools.contracts import Grasps, GraspResponse


class NativeGraspDepthTests(unittest.TestCase):
    def setUp(self):
        self.backend = NativeBackend(None, SimpleNamespace(sampler_cache=2), None)
        self.predicted = np.repeat(np.eye(4)[None], 3, axis=0)
        self.predicted[:, 0, 3] = [0., .01, .02]
        self.sampler = Mock()
        self.sampler.run_inference.return_value = (
            torch.tensor(self.predicted), torch.tensor([.9, .8, .7]))
        self.backend.samplers['gloria_m'] = self.sampler
        self.corrected = self.predicted.copy()
        self.corrected[0, 2, 3] = .015
        self.calibrator = Mock()
        self.calibrator.refine.return_value = [
            (self.corrected[0], .015, 'pad_depth_centered'),
            (self.corrected[1], 0., 'target_collision_limited'),
            (self.corrected[2], 0., 'already_centered'),
        ]
        self.backend.depth_calibrators['gloria_m'] = self.calibrator
        self.request = Grasps(gripper_id='gloria_m', points=[[0., 0., 0.]] * 32)

    def call(self):
        with patch.dict(sys.modules, {'graspgenx.grasp_server': SimpleNamespace(GraspGenXSampler=Mock())}):
            return self.backend.grasps(self.request)

    def test_returns_corrected_poses_reranked_by_learned_scores_and_removes_blocked_insertion(self):
        with patch('manipulation_tools.backends.grasp_depth.score_poses', return_value=np.array([.6, .95, .85])) as score:
            result = self.call()
        score.assert_called_once()
        np.testing.assert_allclose(score.call_args.args[2], self.corrected)
        rows = result['grasps']
        self.assertEqual(len(rows), 2)
        self.assertEqual([r['confidence'] for r in rows], [.85, .6])
        self.assertEqual(rows[1]['pose']['position'], [0., 0., .015])
        self.assertEqual(rows[1]['predicted_pose']['position'], [0., 0., 0.])
        self.assertEqual(rows[1]['depth_offset_m'], .015)
        self.assertEqual(rows[1]['collision_status'], 'unchecked')
        self.assertEqual(len(result['depth_rejections']), 1)
        GraspResponse.model_validate(result | {
            'request_id': 'test', 'versions': {}, 'gripper_id': 'gloria_m', 'gripper_version': 'test'})

    def test_no_candidates_returns_empty_without_rescoring(self):
        self.sampler.run_inference.return_value = (torch.tensor([]), torch.tensor([]))
        with patch('manipulation_tools.backends.grasp_depth.score_poses') as score:
            self.assertEqual(self.call()['grasps'], [])
        score.assert_not_called()
        self.calibrator.refine.assert_not_called()

    def test_all_blocked_proposals_return_empty_instead_of_unsafe_fallback(self):
        self.calibrator.refine.return_value = [(g, 0., 'target_collision_limited') for g in self.predicted]
        result = self.call()
        self.assertEqual(result['grasps'], [])
        self.assertEqual(len(result['depth_rejections']), 3)

    def test_franka_preserves_native_behavior(self):
        self.request.gripper_id = 'franka_panda'
        self.backend.samplers['franka_panda'] = self.sampler
        result = self.call()
        self.assertEqual(len(result['grasps']), 3)
        self.assertEqual(result['grasps'][0]['pose']['position'], [0., 0., 0.])
        self.assertNotIn('depth_rejections', result)
        self.calibrator.refine.assert_not_called()


if __name__ == '__main__':
    unittest.main()
