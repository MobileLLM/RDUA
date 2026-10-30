"""Alternative target validation, including failure before a successful candidate."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from codesign.targets import candidate_poses, load_task_targets
from codesign.tools.reachability import ReachabilityTools

POSE = dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0])


class CandidateTests(unittest.TestCase):
    def test_legacy_and_invalid_candidates(self):
        self.assertEqual(candidate_poses(dict(pose=POSE)), [POSE])
        for invalid in ([], None, [None], [dict(position_m=[0, 0], quaternion_wxyz=[1, 0, 0, 0])],
                        [dict(position_m=[0, 0, np.nan], quaternion_wxyz=[1, 0, 0, 0])]):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                candidate_poses(dict(candidate_poses=invalid))

    def validate(self, statuses):
        owner = SimpleNamespace(targets=dict(targets=[dict(id='goal', candidate_poses=[POSE]*3)]))
        tool = ReachabilityTools(owner)
        def solve(*args):
            i = args[-1]
            return dict(status=statuses[i], target=dict(candidate_index=i), images=[])
        with patch.object(tool, '_validate_candidate', side_effect=solve) as solver:
            result = tool.validate_reachability('robot', target_id='goal')
        self.assertEqual(len(tool.results), 1)
        return result, solver.call_count

    def test_any_candidate_succeeds(self):
        result, calls = self.validate(['collision_blocked', 'reachable', 'no_solution_found'])
        self.assertEqual(result['status'], 'reachable')
        self.assertEqual(result['selected_candidate_index'], 1)
        self.assertEqual(calls, 2)

    def test_all_candidates_fail(self):
        result, calls = self.validate(['gripper_incompatible', 'collision_blocked', 'no_solution_found'])
        self.assertNotEqual(result['status'], 'reachable')
        self.assertIsNone(result['selected_candidate_index'])
        self.assertEqual(calls, 3)

    def test_workstation_candidates_and_thickness_openings(self):
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        for cls in TASK_REGISTRY['workstation_assistant']:
            for target in load_task_targets(cls.TASK_ID)['targets']:
                self.assertEqual(len(candidate_poses(target)), 3)
                if target['frame']['entity_id'] != 'speaker':
                    self.assertLessEqual(target['opening_m'], .07)
