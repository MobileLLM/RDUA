"""Local IK, cuRobo service contracts, and MuJoCo endpoint regressions."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
from tempfile import TemporaryDirectory
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import mujoco
import numpy as np
from PIL import Image
from codesign.tools import DesignTools
from codesign.tools.scene import pose_dict
from codesign.tools.reachability import ReachabilityTools
from tests.test_codesign import QuietViewer, config, mount

ROBOT = """schema_version: '6.0'
grid_unit: 0.01
root_module: base
modules:
- {id: base, type: arm, size_units: [1, 1, 1]}
- {id: turn, type: joint, profile: cybergear, rotation_face: '+z'}
- {id: link, type: arm, size_units: [1, 1, 2]}
- {id: hand, type: gripper, profile: piper_hand, mount_face: '-z'}
connections:
- {a: 'base:+z', b: 'turn:-z'}
- {a: 'turn:+z', b: 'link:-z'}
- {a: 'link:+z', b: 'hand:-z'}
"""


class IKTests(unittest.TestCase):
    def test_fk_ik_roundtrip_and_state_isolation(self):
        with TemporaryDirectory() as temp:
            tools = DesignTools(config(temp), QuietViewer())
            try:
                result = tools.submit({'hardware': ROBOT}, mount(), {})
                self.assertTrue(result['valid'], result)
                _, _, body, joints, _ = tools.reachability._chain('robot_a', 'hand')
                original = tools.data.qpos.copy()
                data = mujoco.MjData(tools.model)
                mujoco.mj_copyData(data, tools.model, tools.data)
                data.qpos[tools.model.jnt_qposadr[joints[0]]] = .6
                mujoco.mj_forward(tools.model, data)
                p, q = tools.reachability._pose(tools.model, data, body)
                with patch('codesign.tools.reachability.solve_ik', side_effect=AssertionError('local mode must not call the server')), patch.object(
                        tools.spatial, 'render', wraps=tools.spatial.render) as render:
                    result = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p, q))
                self.assertEqual(result['status'], 'reachable', result)
                self.assertEqual(result['camera_names'], ['scene/camera/camera_1', 'scene/camera/camera_2', 'scene/camera/camera_3'])
                self.assertEqual(len(result['images']), 1)
                size = tools.args.image_size
                with Image.open(tools.output / result['images'][0]) as witness:
                    self.assertEqual(witness.size, (3 * size, size))
                    panels = np.asarray(witness).copy()
                # Every panel must match the named scene camera at the IK endpoint,
                # including the target/achieved markers, rather than the live pose.
                endpoint = render.call_args.args[0]
                markers = render.call_args.kwargs['markers']
                for index, camera in enumerate(result['camera_names']):
                    single = tools.spatial.render(endpoint, camera, markers=markers)
                    with Image.open(tools.output / single['images'][0]) as frame:
                        np.testing.assert_allclose(panels[:, index * size:(index + 1) * size], np.asarray(frame), rtol=0, atol=1)
                np.testing.assert_array_equal(original, tools.data.qpos)
                self.assertEqual(result['backend'], 'local')
                tools.args.manipulation_url = ''
                with patch('codesign.tools.reachability.solve_ik', side_effect=AssertionError('empty URL must use local IK')):
                    far = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p + [10,0,0], q), attempts=1, max_iterations=10)
                self.assertEqual(far['status'], 'no_solution_found')
                self.assertEqual(far['backend'], 'local')
                self.assertEqual(len(far['images']), 1)
                np.testing.assert_array_equal(original, tools.data.qpos)
            finally: tools.close()

    def test_per_target_tolerances_control_endpoint_acceptance(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <body name="robot/hand"><geom type="sphere" size=".01"/></body>
        </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        owner = SimpleNamespace(model=model, data=data, loaded_revision=1,
            args=SimpleNamespace(seed=0, manipulation_url='http://test'), spatial=SimpleNamespace(render=lambda *a, **kw: {'images': []}))
        tool = ReachabilityTools(owner)
        robot = SimpleNamespace(gripper_controls={'hand': SimpleNamespace(open_targets={})})
        p, q = tool._pose(model, data, 1)
        owner.targets = dict(targets=[dict(id='test', pose=pose_dict(p, q))])
        target = dict(candidate_index=0, pose_world=pose_dict(p + [.02, 0, 0], [np.cos(.1), 0, 0, np.sin(.1)]),
                      requested_opening_m=.07, compatibility='within_nominal_opening', contact_body_id=None)
        with patch.object(tool, '_chain', return_value=(robot, 'hand', 1, [], set())), patch(
                'codesign.tools.reachability.resolve_target', side_effect=lambda *a: (data, target)), patch(
                'codesign.tools.reachability.solve_ik', return_value=dict(joints={}, feasible=True, solver_success=False, collision_status='clear')):
            for pt, ot, expected in [
                (.005, .05, 'no_solution_found'),
                (.03, .05, 'no_solution_found'),
                (.005, .3, 'no_solution_found'),
                (.03, .3, 'reachable'),
            ]:
                with self.subTest(position_tol=pt, orientation_tol=ot):
                    target.update(position_error_tol=pt, orientation_error_tol=ot)
                    result = tool.validate_reachability('a', target_id='test')
                    self.assertEqual(result['status'], expected)
                    self.assertEqual(result['position_tolerance_m'], pt)
                    self.assertEqual(result['orientation_tolerance_rad'], ot)
            target.update(position_error_tol=result['position_error_m'],
                          orientation_error_tol=result['orientation_error_rad'])
            self.assertEqual(tool.validate_reachability('a', target_id='test')['status'], 'reachable')
            with patch.object(tool, '_contacts', return_value=([{'penetration_m': .01}], [])):
                self.assertEqual(tool.validate_reachability('a', target_id='test')['status'], 'collision_blocked')

    def test_contact_penetration_is_not_excused(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
        <body name="robot/finger"><freejoint/><geom type="sphere" size=".1"/></body>
        <body name="object" pos=".15 0 0"><geom type="sphere" size=".1"/></body>
        </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        tool = ReachabilityTools(SimpleNamespace(model=model))
        blocked, _ = tool._contacts(data, {1}, 2)
        self.assertTrue(blocked)

    def test_scene_aware_service_and_failures(self):
        from unittest.mock import patch
        from manipulation_tools.client import Result
        class FakeClient:
            registrations = []
            batches = []
            scenes = []
            deleted = []
            def __init__(self, *a, **kw): pass
            def register(self, **spec):
                self.registrations.append(spec)
                return Result('', {}, {'kinematics_id': 'registered-hand'})
            def wait_ready(self, identity, **kw):
                return Result('', {}, {'status':'ready', 'collision_ready': True})
            def scene(self, **spec):
                from manipulation_tools.contracts import SceneRequest
                SceneRequest(**spec)
                for obstacle in spec['obstacles']:
                    assert (Path(obstacle['asset_root']) / obstacle['mesh']).is_file()
                self.scenes.append(spec)
                return {'scene_id': f'scene-{len(self.scenes)}'}
            def delete_scene(self, identity, session_id):
                self.deleted.append((identity, session_id))
            def ik(self, **spec):
                self.batches.append(spec)
                return Result('', {}, {'scene_id': spec['scene_id'], 'solutions':[{'index':i,'success':True,
                    'collision_status': 'clear', 'self_collision_check': 'enabled',
                    'joints':spec['current_joints']} for i in range(len(spec['targets']))]})
        with TemporaryDirectory() as temp, patch('manipulation_tools.client.Client', FakeClient):
            args = config(temp)
            args.manipulation_url = 'http://test'
            tools = DesignTools(args, QuietViewer())
            try:
                assignments = {t['id']:'robot_a' for t in tools.targets['targets']}
                result = tools.submit({'hardware':ROBOT}, mount(), assignments)
                self.assertTrue(result['valid'], result)
                self.assertEqual(tools.kinematics['robot_a/hand']['kinematics_id'], 'registered-hand')
                self.assertFalse(result['satisfied'])  # fake service returns the start pose
                expected_candidates = sum(len(t.get('candidate_poses', [t['pose']])) for t in tools.targets['targets'])
                self.assertEqual(len(FakeClient.batches), expected_candidates)
                self.assertEqual(len(FakeClient.scenes), expected_candidates)
                for index, batch in enumerate(FakeClient.batches):
                    self.assertEqual(len(batch['targets']), 1)
                    self.assertEqual(batch['scene_id'], f'scene-{index + 1}')
                    self.assertEqual(batch['session_id'], FakeClient.scenes[index]['session_id'])
                    self.assertIn((batch['scene_id'], batch['session_id']), FakeClient.deleted)
                # A collision-free current pose must not pass when cuRobo finds no solution.
                _, _, body, _, _ = tools.reachability._chain('robot_a', 'hand')
                p, q = tools.reachability._pose(tools.model, tools.data, body)
                tools.targets['targets'].append(dict(id='test', pose=pose_dict(p, q)))
                target = dict(candidate_index=0, pose_world=pose_dict(p, q), requested_opening_m=.035,
                              compatibility='within_nominal_opening', contact_body_id=None)
                baseline = mujoco.MjData(tools.model)
                mujoco.mj_copyData(baseline, tools.model, tools.data)
                with patch('codesign.tools.reachability.resolve_target', return_value=(baseline, target)), patch(
                        'mujoco.mj_jac', side_effect=AssertionError('local IK must never run')):
                    accepted = tools.reachability.validate_reachability('robot_a', target_id='test')
                tools.targets['targets'].pop()
                self.assertEqual(accepted['status'], 'reachable', accepted)
                self.assertEqual(accepted['backend'], 'curobo')
                for name, value in tools.env.robots['robot_a'].gripper_controls['hand'].open_targets.items():
                    self.assertAlmostEqual(FakeClient.registrations[-1]['locked_joints'][name], value / 2)
                def no_solution(client, **spec):
                    return {'scene_id': spec['scene_id'], 'solutions': [{'success': False}]}
                with patch.object(FakeClient, 'ik', no_solution), patch(
                        'mujoco.mj_jac', side_effect=AssertionError('local IK must never run')):
                    unsolved = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p, q))
                self.assertEqual(unsolved['status'], 'no_solution_found')
                self.assertEqual(unsolved['images'], [])
                def best_effort(client, **spec):
                    self.assertTrue(spec['return_best_effort'])
                    self.assertGreater(spec['position_tolerance_m'], 0)
                    self.assertGreater(spec['rotation_tolerance_rad'], 0)
                    return {'scene_id': spec['scene_id'], 'solutions': [{'success': False, 'joints': None,
                        'self_collision_check': 'enabled', 'collision_status': 'no_valid_solution',
                        'best_effort': {'joints': spec['current_joints'], 'feasible': True, 'collision_status': 'clear'}}]}
                for offset, status in [(0., 'reachable'), (10., 'no_solution_found')]:
                    with patch.object(FakeClient, 'ik', best_effort):
                        candidate = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p + [offset, 0, 0], q))
                    self.assertEqual(candidate['status'], status, candidate)
                    self.assertFalse(candidate['backend_success'])
                    self.assertTrue(candidate['backend_feasible'])
                    self.assertIn('position_error_m', candidate)
                    self.assertIn('orientation_error_rad', candidate)
                    self.assertIn('achieved_pose_world', candidate)
                    self.assertTrue(candidate['joint_positions'])
                    self.assertEqual(len(candidate['images']), 1)
                    with Image.open(tools.output / candidate['images'][0]) as witness:
                        self.assertEqual(witness.size, (3 * tools.args.image_size, tools.args.image_size))
                def infeasible(client, **spec):
                    result = best_effort(client, **spec)
                    result['solutions'][0]['best_effort'].update(feasible=False, collision_status='no_valid_solution')
                    return result
                with patch.object(FakeClient, 'ik', infeasible):
                    blocked = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p, q))
                self.assertEqual(blocked['status'], 'no_solution_found')
                self.assertFalse(blocked['backend_feasible'])
                self.assertTrue(blocked['images'])
                def out_of_limits(client, **spec):
                    response = infeasible(client, **spec)
                    response['solutions'][0]['best_effort']['joints'] = dict.fromkeys(spec['current_joints'], 100.)
                    return response
                with patch.object(FakeClient, 'ik', out_of_limits):
                    invalid = tools.reachability.validate_reachability('robot_a', pose=pose_dict(p, q))
                self.assertNotEqual(invalid['status'], 'reachable')
                self.assertFalse(invalid['joint_limits_satisfied'])
                self.assertTrue(invalid['images'])
                def unchecked(client, **spec):
                    return {'scene_id': spec['scene_id'], 'solutions': [{'success': True,
                        'collision_status': 'unchecked', 'self_collision_check': 'enabled',
                        'joints': spec['current_joints']}]}
                with patch.object(FakeClient, 'ik', unchecked):
                    failure = tools._check_reachability(assignments)
                self.assertTrue(all(row['status'] == 'error' for row in failure['targets']))
                for method in ('scene', 'ik'):
                    with patch.object(FakeClient, method, side_effect=RuntimeError('service unavailable')), patch(
                            'mujoco.mj_jac', side_effect=AssertionError('local IK must never run')):
                        failure = tools._check_reachability(assignments)
                    self.assertFalse(failure['satisfied'])
                    self.assertTrue(all(row['status'] == 'error' for row in failure['targets']))
                    self.assertFalse(tools.finish()['finished'])
                with patch.object(FakeClient, 'wait_ready', return_value={'collision_ready': False}):
                    failure = tools._check_reachability(assignments)
                self.assertTrue(all(row['status'] == 'error' for row in failure['targets']))
                with patch.object(FakeClient, 'ik', return_value={'scene_id': 'wrong', 'solutions': []}):
                    failure = tools._check_reachability(assignments)
                self.assertTrue(all(row['status'] == 'error' for row in failure['targets']))
                with patch.object(tools.reachability, 'validate_reachability', return_value={'status':'reachable'}) as solve:
                    result = tools._check_reachability(assignments)
                    self.assertTrue(result['satisfied'])
                    self.assertEqual(solve.call_count, 2)
                    self.assertFalse(tools.finished)
                    self.assertFalse((tools.output/'result.json').exists())
                    self.assertTrue(tools.finish()['finished'])
                    self.assertTrue((tools.output/'result.json').is_file())
                    self.assertFalse(tools._check_reachability({})['satisfied'])
                    self.assertFalse((tools.output/'result.json').exists())
            finally: tools.close()


class CollisionSceneTests(unittest.TestCase):
    def test_scene_tracks_moving_geometry_and_keeps_other_robots(self):
        import trimesh
        from codesign.tools.kinematics import collision_scene
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <body name="robot/arm" pos="10 0 0"><geom type="box" size=".1 .1 .1"/></body>
          <body name="robot/other" pos="2 0 0"><geom type="box" size=".1 .1 .1"/></body>
          <body name="drawer"><joint type="slide" axis="1 0 0"/>
            <geom type="box" size=".1 .1 .1"/>
            <geom type="box" size="5 5 5" contype="0" conaffinity="0"/>
          </body>
        </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        robot = SimpleNamespace(root_link='arm', links=[SimpleNamespace(id='arm')])
        owner = SimpleNamespace(model=model, env=SimpleNamespace(robots={'a': robot}))
        with TemporaryDirectory() as temp:
            for position in (0., -1.):
                data.qpos[0] = position
                mujoco.mj_forward(model, data)
                obstacle, = collision_scene(owner, data, 'a', temp)
                mesh = trimesh.load(Path(obstacle['asset_root']) / obstacle['mesh'], force='mesh')
                np.testing.assert_allclose(mesh.bounds[:, 0], [position - .1, 2.1])
                self.assertEqual(len(mesh.split()), 2)

    def test_pose_matching_inside_table_is_rejected(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <body name="robot/hand"><joint type="slide"/>
            <geom type="sphere" size=".1"/></body>
          <body name="table" pos="0 0 -.08"><geom type="box" size="1 1 .05"/></body>
        </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        owner = SimpleNamespace(model=model, data=data, loaded_revision=1,
            args=SimpleNamespace(seed=0), spatial=SimpleNamespace(render=lambda *a, **kw: {'images': []}))
        tool = ReachabilityTools(owner)
        robot = SimpleNamespace(gripper_controls={'hand': SimpleNamespace(open_targets={})})
        p, q = tool._pose(model, data, 1)
        with patch.object(tool, '_chain', return_value=(robot, 'hand', 1, [], set())), patch(
                'codesign.tools.reachability.solve_ik', return_value=dict(joints={}, feasible=True, solver_success=False, collision_status='clear')):
            result = tool.validate_reachability('a', pose=pose_dict(p, q))
        self.assertEqual(result['status'], 'collision_blocked')
        self.assertTrue(result['collisions'])

    def test_plane_export_covers_reachable_halfspace(self):
        import trimesh
        from codesign.tools.kinematics import collision_scene
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <geom type="plane" size="1 1 .1"/>
          <body name="robot/arm" pos="2 3 1"><geom type="box" size=".1 .1 .1"/></body>
        </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        robot = SimpleNamespace(root_link='arm', links=[SimpleNamespace(id='arm')])
        owner = SimpleNamespace(model=model, env=SimpleNamespace(robots={'a': robot}))
        with TemporaryDirectory() as temp:
            obstacle, = collision_scene(owner, data, 'a', temp)
            mesh = trimesh.load(Path(obstacle['asset_root']) / obstacle['mesh'], force='mesh')
            self.assertAlmostEqual(mesh.bounds[1, 2], 0.)
            self.assertLess(mesh.bounds[0, 2], -1.)
            self.assertTrue(mesh.contains([[2, 3, -.5]])[0])
