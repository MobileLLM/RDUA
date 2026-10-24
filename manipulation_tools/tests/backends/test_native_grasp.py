"""Verify native learned predictions survive the wire API unchanged."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import numpy as np
import unittest
from unittest.mock import Mock, patch

try:
    import torch
except ImportError:
    torch = None

from manipulation_tools.backends.native import NativeBackend, installed_grippers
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

    def test_seed_replays_after_other_requests_and_sampler_eviction(self):
        import random
        import trimesh

        self.backend.cfg = self.backend.model = None
        self.request = self.request.model_copy(update={
            'seed': 42, 'filter_collisions': True, 'scene_pc': [[10., 10., 10.]], 'top_k': 3})
        self.sampler.get_gripper_info.return_value = SimpleNamespace(
            collision_mesh=trimesh.creation.box())

        def predict(*args, **kwargs):
            poses = self.predicted.clone()
            poses[:, :3, 3] = torch.rand(3, 3) + np.random.random() + random.random()
            return poses, self.scores

        self.sampler.run_inference.side_effect = predict
        checker = Mock(return_value=np.ones(3, dtype=bool))
        with patch.dict(sys.modules, {'graspgenx.utils.collision_filter':
                SimpleNamespace(filter_colliding_grasps=checker)}):
            first = self.call()
            surface = checker.call_args.kwargs['gripper_surface_points'].copy()
            self.request.seed = 91
            self.assertNotEqual(first, self.call())
            self.backend.samplers.clear()
            self.request.seed = 42
            self.assertEqual(first, self.call())
            np.testing.assert_array_equal(surface, checker.call_args.kwargs['gripper_surface_points'])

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

    def test_scene_filter_preserves_surviving_predictions(self):
        checker = Mock(return_value=np.array([False, True, True]))
        self.request = Grasps(gripper_id='gloria_m', points=[[0., 0., 0.]] * 32,
            filter_collisions=True, scene_pc=[[0., 0., -0.1]], collision_threshold=.005, top_k=2)
        self.backend.samplers['gloria_m'] = self.sampler
        with patch.dict(sys.modules, {'graspgenx.utils.collision_filter':
                SimpleNamespace(filter_colliding_grasps=checker)}):
            result = self.call()
        self.assertEqual(result['prediction_indices'], [1, 2])
        self.assertEqual([row['confidence'] for row in result['grasps']], self.scores[1:].tolist())
        self.assertEqual([row['pose']['position'] for row in result['grasps']],
            self.predicted[1:, :3, 3].tolist())
        self.assertTrue(all(row['collision_status'] == 'observed_clear' for row in result['grasps']))
        self.assertEqual(result['collision_filter']['rejected_count'], 1)
        self.assertEqual(checker.call_args.kwargs['collision_threshold'], .005)
        np.testing.assert_allclose(checker.call_args.kwargs['scene_pc'], [[0, 0, -.1]])
        GraspResponse.model_validate(result | {'request_id': 'test', 'versions': {},
            'gripper_id': 'gloria_m', 'gripper_version': 'test'})

    def filtered_call(self, masks, top_k):
        self.request = Grasps(gripper_id='gloria_m', points=[[0., 0., 0.]] * 32,
            filter_collisions=True, scene_pc=[[0., 0., -0.1]], num_grasps=3, top_k=top_k)
        self.backend.samplers['gloria_m'] = self.sampler
        checker = Mock(side_effect=masks)
        with patch.dict(sys.modules, {'graspgenx.utils.collision_filter':
                SimpleNamespace(filter_colliding_grasps=checker)}):
            return self.call()

    def test_filters_full_batch_before_output_cap(self):
        result = self.filtered_call([np.array([False, False, True])], top_k=1)
        self.assertEqual(result['prediction_indices'], [2])
        self.assertEqual(self.sampler.run_inference.call_args.kwargs['topk_num_grasps'], 3)
        self.assertEqual(self.sampler.run_inference.call_count, 1)
        self.assertTrue(result['collision_filter']['target_met'])

    def test_replenishes_from_new_batches_without_duplicate_padding(self):
        second = self.predicted.clone()
        second[1:, 0, 3] += .1
        self.sampler.run_inference.side_effect = [
            (self.predicted, self.scores), (second, self.scores)]
        result = self.filtered_call([
            np.array([True, False, False]), np.array([True, True, True])], top_k=2)
        self.assertEqual(result['prediction_indices'], [0, 4])
        self.assertEqual(result['grasps'][1]['pose']['position'], second[1, :3, 3].tolist())
        counts = result['collision_filter']
        self.assertEqual(counts['sampling_attempts'], 2)
        self.assertEqual(counts['generated_count'], 6)
        self.assertEqual(counts['rejected_count'], 2)
        self.assertEqual(counts['duplicate_count'], 1)
        self.assertEqual(counts['surplus_count'], 1)
        self.assertTrue(counts['target_met'])
        self.assertEqual(counts['shortfall_count'], 0)

    def test_duplicate_batches_stop_with_explicit_shortfall(self):
        result = self.filtered_call([np.array([False, True, True])] * 4, top_k=3)
        self.assertEqual(result['prediction_indices'], [1, 2])
        self.assertEqual(self.sampler.run_inference.call_count, 4)
        self.assertEqual(result['collision_filter']['duplicate_count'], 6)
        self.assertEqual(result['collision_filter']['shortfall_count'], 1)
        self.assertFalse(result['collision_filter']['target_met'])

    def test_all_colliding_batches_stop_without_relaxing_filter(self):
        result = self.filtered_call([np.array([False, False, False])] * 4, top_k=2)
        self.assertEqual(result['grasps'], [])
        self.assertEqual(result['collision_filter']['rejected_count'], 12)
        self.assertEqual(result['collision_filter']['shortfall_count'], 2)
        self.assertEqual(self.sampler.run_inference.call_count, 4)

    def test_empty_filtered_batches_are_bounded(self):
        self.sampler.run_inference.return_value = (torch.tensor([]), torch.tensor([]))
        result = self.filtered_call([], top_k=2)
        self.assertEqual(result['grasps'], [])
        self.assertEqual(result['collision_filter']['sampling_attempts'], 4)

    def test_empty_scene_does_not_claim_clearance(self):
        self.request = Grasps(gripper_id='gloria_m', points=[[0., 0., 0.]] * 32,
            filter_collisions=True, scene_pc=[])
        self.backend.samplers['gloria_m'] = self.sampler
        self.assertTrue(all(row['collision_status'] == 'unchecked' for row in self.call()['grasps']))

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


class SceneContractTests(unittest.TestCase):
    def test_filter_requires_finite_scene_and_positive_margin(self):
        for extra in ({'filter_collisions': True}, {'scene_pc': [[float('nan'), 0, 0]]},
                      {'collision_threshold': 0}):
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                Grasps(gripper_id='gloria_m', points=[[0, 0, 0]] * 32, **extra)


class GripperCatalogTests(unittest.TestCase):
    def test_catalog_discovers_custom_hand_and_fingerprints_mesh_changes(self):
        """Custom installed assets participate in capability/version discovery."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "custom_hand").mkdir()
            (root / "custom_hand/config.json").write_text('{}')
            mesh = root / "custom_hand/finger.obj"
            mesh.write_text('v 0 0 0')
            (root / "unconfigured").mkdir()
            modules = {
                'gripper_descriptions': SimpleNamespace(list_grippers=lambda: ['unconfigured', 'custom_hand']),
                'graspgenx.x_grippers': SimpleNamespace(resolve_gripper_asset_dir=lambda name: root / name),
            }
            with patch.dict(sys.modules, modules):
                first = installed_grippers()
                mesh.write_text('v 0 0 1')
                second = installed_grippers()
            self.assertEqual([item['gripper_id'] for item in first], ['custom_hand'])
            self.assertNotEqual(first[0]['version'], second[0]['version'])
