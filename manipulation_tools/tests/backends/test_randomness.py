"""Seed validation and replay across intervening requests and cache misses."""
from pathlib import Path
import random
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from pydantic import ValidationError

from manipulation_tools.backends.native import NativeBackend
from manipulation_tools.backends.randomness import seed_randomness
from manipulation_tools.contracts import Operation

try:
    import torch
except ImportError:
    torch = None


class SeedContractTests(unittest.TestCase):
    def test_seed_range_and_types(self):
        for seed in (None, 0, 4294967295):
            self.assertEqual(Operation(seed=seed).seed, seed)
        for seed in (-1, 4294967296, True, 1.5, '42'):
            with self.assertRaises(ValidationError):
                Operation(seed=seed)


@unittest.skipIf(torch is None, 'optional torch dependency is unavailable')
class RandomnessTests(unittest.TestCase):
    def test_replay_after_intervening_draws(self):
        def draw():
            return random.random(), np.random.random(), torch.rand(1).item()
        seed_randomness(42)
        first = draw()
        seed_randomness(91)
        self.assertNotEqual(first, draw())
        seed_randomness(42)
        self.assertEqual(first, draw())
        seed_randomness(None)
        self.assertNotEqual(first, draw())

    def test_solver_cache_separates_seeds_and_resets_on_reuse(self):
        backend = NativeBackend(None, SimpleNamespace(solver_cache=4), SimpleNamespace(root=Path('/tmp')))
        backend._planning_robot = Mock(return_value={})
        for method, module, constructor, config, argument in (
            ('_solver', 'curobo.inverse_kinematics', 'InverseKinematics', 'InverseKinematicsCfg', 2),
            ('_planner', 'curobo.motion_planner', 'MotionPlanner', 'MotionPlannerCfg', 20),
        ):
            with self.subTest(method=method):
                factory = Mock(side_effect=lambda _: Mock())
                create = Mock()
                with patch.dict(sys.modules, {module: SimpleNamespace(**{
                    constructor: factory, config: SimpleNamespace(create=create)})}):
                    get = getattr(backend, method)
                    first = get({'kinematics_id': 'robot'}, argument, seed=42)
                    other = get({'kinematics_id': 'robot'}, argument, seed=91)
                    replay = get({'kinematics_id': 'robot'}, argument, seed=42)
                self.assertIs(first, replay)
                self.assertIsNot(first, other)
                self.assertEqual(first.reset_seed.call_count, 2)
                self.assertEqual([c.kwargs['random_seed'] for c in create.call_args_list], [42, 91])
