import math
import unittest

from manipulation_tools.backends.trajectory import action_chunk


class ActionChunkTests(unittest.TestCase):
    def test_dense_collision_samples_do_not_slow_execution(self):
        sparse = action_chunk([[1.]], ['joint'], {'joint': 0.}, 20., 100, 1.)
        dense = action_chunk([[index / 1000] for index in range(1001)],
                             ['joint'], {'joint': 0.}, 20., 100, 1.)
        self.assertEqual(dense['total_steps'], sparse['total_steps'])
        for actual, expected in zip(dense['action_chunk'], sparse['action_chunk']):
            self.assertAlmostEqual(actual['joint'], expected['joint'])

    def test_smooth_timing_starts_and_stops_gently_within_rate_bound(self):
        result = action_chunk([[1.]], ['joint'], {'joint': 0.}, 20., 100, 1., smooth=True)
        values = [0.] + [item['joint'] for item in result['action_chunk']]
        increments = [end - start for start, end in zip(values, values[1:])]
        self.assertLessEqual(max(increments), 0.05)
        self.assertLess(increments[0], max(increments) / 5)
        self.assertLess(increments[-1], max(increments) / 5)
        self.assertEqual(values[-1], 1.)

    def test_rate_bound_includes_initial_state_and_multiple_joints(self):
        current = {'a': .5, 'b': -1.}
        result = action_chunk([[.5, -1.], [1.5, -2.], [-.5, .1]],
            ['a', 'b'], current, 10., 100, 2.)
        previous = current
        for target in result['action_chunk']:
            for name in current:
                self.assertLessEqual(abs(target[name]-previous[name]), .2 + 1e-12)
            previous = target
        self.assertAlmostEqual(previous['a'], -.5)
        self.assertAlmostEqual(previous['b'], .1)
        self.assertFalse(result['truncated'])
        self.assertEqual(result['total_steps'], len(result['action_chunk']))
        self.assertEqual(result['duration_seconds'], result['total_steps']/10.)

    def test_truncation_preserves_prefix_and_handles_small_rates(self):
        full = action_chunk([[1.]], ['joint'], {'joint': 0.}, 20., 100, 1.)
        partial = action_chunk([[1.]], ['joint'], {'joint': 0.}, 20., 3, 1.)
        self.assertEqual(partial['action_chunk'], full['action_chunk'][:3])
        self.assertEqual(partial['total_steps'], 20)
        self.assertTrue(partial['truncated'])
        tiny = action_chunk([[1.]], ['joint'], {'joint': 0.}, 10., 16, 1e-6)
        self.assertEqual(len(tiny['action_chunk']), 16)
        self.assertGreaterEqual(tiny['total_steps'], 10_000_000)

    def test_stationary_path_returns_one_hold_without_padding(self):
        result = action_chunk([[.3], [.3]], ['joint'], {'joint': .3}, 10., 16, 2.)
        self.assertEqual(result['action_chunk'], [{'joint': .3}])
        self.assertEqual(result['total_steps'], 1)
        self.assertFalse(result['truncated'])

    def test_nonfinite_and_malformed_path_rejected(self):
        for path in ([[math.nan]], [[math.inf]], [[0., 1.]]):
            with self.assertRaises(ValueError):
                action_chunk(path, ['joint'], {'joint': 0.}, 10., 16, 2.)


if __name__ == '__main__':
    unittest.main()
