"""Physical-scene regression checks for measured geometry and non-executing queries."""
from pathlib import Path
import json
import unittest
from unittest.mock import Mock

import mujoco
import numpy as np

from codesign.target_annotation.geometry import SceneGeometry, snapshot_id
from codesign.target_annotation.models import RunConfig
from codesign.target_annotation.primitives.candidates import grasp_candidates
from codesign.target_annotation.primitives.controller import PrimitiveController
from codesign.target_annotation.primitives.preflight import Preflight
from codesign.target_annotation.simulation.environment import make_environment
from codesign.target_annotation.execution.worker import validate


class AnnotationGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = make_environment('put_green_cube_from_desk_to_shelf2')
        cls.geometry = SceneGeometry(cls.env)

    @classmethod
    def tearDownClass(cls):
        cls.env.close()

    def setUp(self):
        self.env.reset(seed=0)

    def checker(self, **kwargs):
        return Preflight(self.env, self.geometry, **kwargs)

    def test_body_origin_is_distinct_from_collision_center(self):
        result = self.geometry.geometry('rubik_cube')
        self.assertAlmostEqual(result['bounds_local']['size'][0], .04882751, places=6)
        self.assertGreater(result['bounds_world']['center'][2] - result['frame_pose_world'][2], .024)
        self.assertIn('not a geometric center', result['frame_semantics'])
        json.dumps(result, allow_nan=False)

    def test_unknown_geom_reports_exact_available_ids(self):
        expected=self.geometry.geometry('rubik_cube')['geoms'][0]['geom']
        with self.assertRaises(ValueError) as error:
            self.geometry.select('rubik_cube',geom='missing')
        self.assertIn(expected,str(error.exception))

    def test_contact_patch_is_at_tcp_not_wrist(self):
        hand = self.geometry.hand_geometry(.06)
        self.assertAlmostEqual(hand['pads'][0]['center_tcp'][0], .03, places=5)
        self.assertAlmostEqual(hand['pads'][1]['center_tcp'][0], -.03, places=5)
        self.assertLess(abs(hand['pads'][0]['center_tcp'][2]), .01)

    def test_empty_space_is_clear_but_not_a_grasp(self):
        target = [-.35, 0., .875, 0., 1., 0., 0.]
        self.assertTrue(self.checker().check_pose(target, .07)['feasible'])
        grasp = self.checker().check_grasp('rubik_cube', target)
        self.assertFalse(grasp['feasible'])
        self.assertEqual(grasp['reason'], 'no_target_contact_during_closure')

    def test_demonstrated_cube_grasp_has_opposing_contacts(self):
        result = self.checker().check_grasp('rubik_cube', [-.35, 0., .781845, 0., 1., 0., 0.])
        self.assertTrue(result['feasible'], result)
        self.assertEqual({p['finger'] for p in result['predicted_contacts']}, {'link7', 'link8'})
        self.assertAlmostEqual(result['estimated_contact_opening_m'], .04883, delta=.0002)

    def test_queries_preserve_full_live_state_and_model(self):
        runtime = self.env.runtime
        data_fields = ('qpos', 'qvel', 'qacc', 'ctrl', 'mocap_pos', 'mocap_quat', 'qacc_warmstart')
        before = {key: getattr(runtime.data, key).copy() for key in data_fields}
        friction, margins = runtime.model.geom_friction.copy(), runtime.model.geom_margin.copy()
        target, time = runtime.target.copy(), runtime.data.time
        before_id = snapshot_id(runtime.data)
        self.geometry.hand_geometry(.04)
        self.checker().check_grasp('rubik_cube', [-.35, 0., .781845, 0., 1., 0., 0.])
        candidates = grasp_candidates(self.checker(), 'rubik_cube', max_candidates=1)
        self.assertTrue(candidates['candidates'], candidates)
        for key in data_fields:
            np.testing.assert_array_equal(getattr(runtime.data, key), before[key])
        np.testing.assert_array_equal(runtime.model.geom_friction, friction)
        np.testing.assert_array_equal(runtime.model.geom_margin, margins)
        np.testing.assert_array_equal(runtime.target, target)
        self.assertEqual(runtime.data.time, time)
        self.assertEqual(snapshot_id(runtime.data), before_id)

    def test_path_rejects_table_between_clear_endpoints(self):
        start, end = [-.35, 0., 1.1, 0., 1., 0., 0.], [-.35, 0., .4, 0., 1., 0., 0.]
        self.assertTrue(self.checker().check_pose(start, .07)['feasible'])
        self.assertTrue(self.checker().check_pose(end, .07)['feasible'])
        result = self.checker().check_path([start, end], .07)
        self.assertFalse(result['feasible'])
        self.assertTrue(any(p['b']['entity'] == 'desk' for p in result['violations']))

    def test_carried_object_is_checked_even_when_hand_is_clear(self):
        target = self.env.runtime.tcp_pose()
        target[2] -= .03
        self.assertTrue(self.checker().check_pose(target)['feasible'])
        result = self.checker(carried='rubik_cube').check_pose(target)
        self.assertFalse(result['feasible'])
        self.assertTrue(any(p['a']['entity'] == 'rubik_cube' and p['b']['entity'] == 'desk'
                            for p in result['violations']))

    def test_carried_support_can_separate_but_not_deepen_or_reenter(self):
        start=self.env.runtime.tcp_pose().tolist()
        up=list(start); up[2]+=.03
        down=list(start); down[2]-=.01
        lift=self.checker(carried='rubik_cube').check_path([start,up])
        self.assertTrue(lift['feasible'],lift)
        self.assertTrue(lift['initial_support_contacts'])
        for path in ([start,down],[start,up,start],[start,start]):
            result=self.checker(carried='rubik_cube').check_path(path)
            self.assertFalse(result['feasible'],result)

    def test_carry_preserves_measured_grip_depth_without_allowing_deeper_closure(self):
        target=[-.35,0.,.781845,0.,1.,0.,0.]
        snapshot=self.checker().scene
        snapshot.configure(target,.043)
        self.env.runtime.data.qpos[:]=snapshot.data.qpos
        mujoco.mj_forward(self.env.runtime.model,self.env.runtime.data)
        # Model the post-step condition: qpos advanced but geometry caches have
        # not yet been recomputed. Baseline and proposals must use one snapshot.
        self.geometry.set_opening(self.env.runtime.data,.041)
        lifted=list(target); lifted[2]+=.1
        checker=self.checker(carried='rubik_cube')
        self.assertTrue(checker.scene.grasp_contact_depths)
        result=checker.check_pose(lifted)
        self.assertTrue(result['feasible'],result)
        deeper=self.checker(carried='rubik_cube').check_pose(lifted,opening_m=.035)
        self.assertFalse(deeper['feasible'],deeper)

    def test_candidate_queries_are_deterministic(self):
        a = grasp_candidates(self.checker(), 'rubik_cube', max_candidates=2)
        b = grasp_candidates(self.checker(), 'rubik_cube', max_candidates=2)
        self.assertEqual(a, b)
        self.assertTrue(a['candidates'])
        self.assertLess(a['candidates'][0]['tcp_pose'][2], .81)

    def test_rejected_candidates_report_measured_obstruction(self):
        env = make_environment('open_top_drawer')
        try:
            result = grasp_candidates(Preflight(env), 'drawer_unit', link='top',
                geom='workspace/object/drawer_unit/top_pull_collision',
                approach_direction_world=(0., 1., 0.))
            self.assertFalse(result['candidates'])
            example = result['rejection_examples']['open_hand_blocked']
            self.assertTrue(any(pair['b']['entity'] == 'desk'
                                for pair in example['violations']))
            self.assertIn('tcp_pose', example)
            self.assertEqual(len(result['rejection_examples']), 1)
        finally:
            env.close()

    def test_rejected_query_does_not_latch_or_consume_motion_budget(self):
        controller = PrimitiveController(self.env, Mock(), RunConfig('test', Path('/tmp/unused')))
        result = controller.dispatch('check_grasp', ['rubik_cube', [-.35, 0., .875, 0., 1., 0., 0.]],
                                     {'opening_m': .07})
        self.assertFalse(result['feasible'])
        self.assertIsNone(controller.failure)
        self.assertEqual(controller.constraints, [])
        self.assertEqual(controller.geometry_queries, 1)

    def test_preflight_computation_exhaustion_is_recoverable(self):
        controller = PrimitiveController(self.env, Mock(), RunConfig('test', Path('/tmp/unused'), preflight_samples=1))
        result = controller.dispatch('check_path', [[[-.35, 0., 1.1, 0., 1., 0., 0.],
                                                    [-.35, 0., 1.2, 0., 1., 0., 0.]]], {})
        self.assertEqual(result['reason'], 'preflight_budget_exceeded')
        self.assertIsNone(controller.failure)

    def test_new_worker_queries_are_available(self):
        validate('''def main(api):
    g = api.geometry('rubik_cube')
    api.hand_geometry(opening_m=.07)
    api.check_pose(api.tcp_pose())
    api.check_path([api.tcp_pose(), api.tcp_pose()])
    api.check_grasp('rubik_cube', api.tcp_pose())
    api.grasp_candidates('rubik_cube', max_candidates=1)
''')

    def test_geometry_refreshes_after_articulation_motion(self):
        before = self.geometry.geometry('drawer_unit', link='top')
        joint = self.env.runtime.model.joint('workspace/object/drawer_unit/top_slide').id
        self.env.runtime.data.qpos[self.env.runtime.model.jnt_qposadr[joint]] = .2
        mujoco.mj_forward(self.env.runtime.model, self.env.runtime.data)
        after = self.geometry.geometry('drawer_unit', link='top')
        self.assertNotEqual(before['snapshot_id'], after['snapshot_id'])
        self.assertAlmostEqual(before['bounds_world']['center'][1] - after['bounds_world']['center'][1], .2)
        np.testing.assert_allclose(before['bounds_local']['size'], after['bounds_local']['size'])


class AnnotationInteractionGeometryTests(unittest.TestCase):
    def test_lamp_link_query_includes_actual_rocker(self):
        env = make_environment('turn_off_lamp')
        try:
            geometry = SceneGeometry(env)
            result = geometry.geometry('lamp', link='switch')
            self.assertTrue(any('rocker_collision' in g['geom'] for g in result['geoms']))
            self.assertFalse(any('bezel' in g['geom'] for g in result['geoms']))
            controller = PrimitiveController(env, Mock(), RunConfig('test', Path('/tmp/unused')))
            self.assertEqual(controller.dispatch('geometry', ['lamp'], {'link': 'switch'}), result)
        finally:
            env.close()


if __name__ == '__main__':
    unittest.main()
