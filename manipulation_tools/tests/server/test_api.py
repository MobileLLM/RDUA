"""HTTP contracts, registration lifecycle, and scene/source isolation."""
from pathlib import Path
import tempfile
import threading
import time
import unittest

from fastapi.testclient import TestClient
from pydantic import ValidationError
from manipulation_tools.contracts import Pose
from manipulation_tools.backends.trajectory import action_chunk
from manipulation_tools.server.app import create_app
from manipulation_tools.server.config import Runtime, load_paths, load_runtime
from manipulation_tools.server.storage import Storage


URDF = '''<robot name="test"><link name="base"><collision><geometry><box size=".1 .1 .1"/></geometry></collision></link><link name="tool"/><joint name="j" type="revolute"><parent link="base"/><child link="tool"/><axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="1" velocity="1"/></joint></robot>'''


class FakeBackend:
    def __init__(self, paths, runtime, storage):
        self.ready = False
        self.versions = {'test': '1'}
        self.grippers = [{'gripper_id': 'gloria_m', 'version': '1'}]
        self.scenes_seen = []
        self.continuations_seen = []

    def initialize(self):
        self.ready = True

    def prepare(self, record):
        record['collision_ready'] = True

    def ik(self, request, record, scene):
        self.scenes_seen.append(scene)
        return {'solutions': [{'index': 0, 'success': scene is None or not scene['obstacles'], 'joints': {'j': 0},
            'position_error_m': 0., 'rotation_error_rad': 0., 'collision_status': 'unchecked',
            'self_collision_check': 'enabled', 'collision_geometry': None}],
            'scene_id': scene['scene_id'] if scene else None, 'scene_revision': scene['revision'] if scene else None}

    def trajectory(self, request, record, scene):
        self.scenes_seen.append(scene)
        self.continuations_seen.append(request.continuation_poses)
        success = scene is None or not scene['obstacles']
        chunk = action_chunk([[1.]], ['j'], request.current_joints, request.control_frequency,
            request.chunks, request.max_joint_angle_target_change) if success else {
                'action_chunk': [], 'total_steps': 0, 'truncated': False, 'duration_seconds': 0.}
        return chunk | {'failure_reason': None if success else 'Scene obstacle blocks the path.', 'success': success, 'control_frequency': request.control_frequency,
            'max_joint_angle_target_change': request.max_joint_angle_target_change,
            'collision_status': 'clear' if success else 'no_valid_solution',
            'self_collision_check': 'enabled', 'collision_geometry': None,
            'scene_id': scene['scene_id'] if scene else None, 'scene_revision': scene['revision'] if scene else None}

    def trajectory_batch(self, request, record, scene):
        from manipulation_tools.contracts import Trajectory
        common = request.model_dump(exclude={'final_pose', 'final_poses', 'approach_pose', 'approach_poses',
                                            'continuation_poses', 'continuation_pose_sequences'})
        return {'trajectories': [self.trajectory(Trajectory(**common, final_pose=target,
            approach_pose=None if request.approach_poses is None else request.approach_poses[index],
            continuation_poses=None if request.continuation_pose_sequences is None
                else request.continuation_pose_sequences[index]), record, scene)
            | {'index': index} for index, target in enumerate(request.final_poses)]}


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.config = self.root/'config.yaml'
        self.config.write_text('paths:\n    data_dir: data\n    curobo: c\n    graspgenx: g\n    gloria_source: m\n')
        self.app = create_app(self.config, FakeBackend)
        self.client = self.enterContext(TestClient(self.app))
        for _ in range(100):
            if self.client.get('/health/ready').status_code == 200:
                break
            time.sleep(.001)

    def register(self, gripper_id='gloria_m'):
        (self.root/'robot.urdf').write_text(URDF)
        spec = {'asset_root': str(self.root), 'urdf': 'robot.urdf', 'base_link': 'base', 'tool_link': 'tool',
            'gripper_id': gripper_id, 'active_joints': ['j'], 'default_joints': {'j': 0}}
        result = self.client.post('/v1/kinematics', json=spec)
        self.assertEqual(result.status_code, 202, result.text)
        identity = result.json()['kinematics_id']
        for _ in range(100):
            status = self.client.get('/v1/kinematics/'+identity).json()
            if status['status'] == 'ready':
                break
            time.sleep(.001)
        self.assertEqual(status['status'], 'ready')
        return identity, spec

    def test_arbitrary_gripper_kinematics_do_not_require_learned_assets(self):
        """Planning uses the robot URDF, independently of learned hand assets."""
        identity, _ = self.register('custom_hand_v2')
        response = self.client.post('/v1/ik', json={
            'kinematics_id': identity, 'gripper_id': 'custom_hand_v2',
            'current_joints': {'j': 0}, 'targets': [{}],
        })
        self.assertEqual(response.status_code, 200, response.text)
        self.assertTrue(response.json()['solutions'][0]['success'])
        self.assertEqual(response.json()['gripper_id'], 'custom_hand_v2')
        response = self.client.post('/v1/grasps', json={
            'gripper_id': 'custom_hand_v2', 'points': [[0, 0, 0]] * 32,
        })
        self.assertEqual(response.status_code, 422, response.text)
        self.assertEqual(response.json()['error']['code'], 'unsupported_capability')

    def test_gripper_ids_cannot_escape_asset_directories(self):
        """Open-ended IDs remain names, never paths passed to asset loaders."""
        from manipulation_tools.contracts import Grasps

        for name in ('../hand', '/tmp/hand', '', 'hand/subdir'):
            with self.subTest(name=name), self.assertRaises(ValidationError):
                Grasps(gripper_id=name, points=[[0, 0, 0]] * 32)

    def test_trajectory_failure_reason_survives_single_and_batch_http_responses(self):
        identity, _ = self.register()
        scene = self.client.post('/v1/scenes', json={'session_id': 'failure', 'obstacles': [
            {'kind': 'box', 'name': 'block', 'dimensions': [1, 1, 1]}]}).json()
        common = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'current_joints': {'j': 0},
                  'scene_id': scene['scene_id'], 'session_id': 'failure'}
        for endpoint, targets in (('/v1/trajectory', {'final_pose': {}}),
                                  ('/v1/trajectory/batch', {'final_poses': [{}]})):
            response = self.client.post(endpoint, json=common | targets)
            self.assertEqual(response.status_code, 200, response.text)
            data = response.json()
            row = data['trajectories'][0] if 'trajectories' in data else data
            self.assertFalse(row['success'])
            self.assertEqual(row['action_chunk'], [])
            self.assertEqual(row['self_collision_check'], 'enabled')
            self.assertEqual(row['failure_reason'], 'Scene obstacle blocks the path.')

    def test_identity_scene_isolation_and_reset(self):
        identity, spec = self.register()
        self.assertEqual(self.client.post('/v1/kinematics', json=spec).json()['kinematics_id'], identity)
        scene = self.client.post('/v1/scenes', json={'session_id': 'a', 'obstacles': [{'kind': 'box', 'name': 'block', 'dimensions': [1, 1, 1]}]}).json()
        payload = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'targets': [{}], 'current_joints': {'j': 0}}
        self.assertTrue(self.client.post('/v1/ik', json=payload).json()['solutions'][0]['success'])
        collision = self.client.post('/v1/ik', json=payload | {'scene_id': scene['scene_id'], 'session_id': 'a'})
        self.assertFalse(collision.json()['solutions'][0]['success'])
        self.assertEqual(self.client.post('/v1/ik', json=payload | {'scene_id': scene['scene_id'], 'session_id': 'b'}).status_code, 404)
        self.assertTrue(self.client.post('/v1/ik', json=payload).json()['solutions'][0]['success'])
        self.assertIsNone(self.app.state.backend.scenes_seen[-1])
        self.assertEqual(self.client.delete('/v1/kinematics/'+identity).status_code, 200)
        self.assertEqual(self.client.post('/v1/ik', json=payload).status_code, 404)

    def test_failed_ik_best_effort_survives_http_contract(self):
        from unittest.mock import patch
        identity, _ = self.register()
        scene = self.client.post('/v1/scenes', json={'session_id': 'best-effort', 'obstacles': []}).json()
        candidate = dict(joints={'j': .3}, pose_world={'position': [.1, .2, .3], 'quaternion_wxyz': [1, 0, 0, 0]},
                         position_error_m=.02, rotation_error_rad=.1, feasible=True, collision_status='clear')

        def solve(request, record, resolved_scene):
            self.assertTrue(request.return_best_effort)
            self.assertEqual(request.position_tolerance_m, .03)
            self.assertEqual(request.rotation_tolerance_rad, .2)
            return dict(solutions=[dict(index=0, success=False, joints=None, position_error_m=.02,
                rotation_error_rad=.1, collision_status='no_valid_solution', self_collision_check='enabled',
                collision_geometry={}, best_effort=candidate)], scene_id=resolved_scene['scene_id'],
                scene_revision=resolved_scene['revision'])

        payload = dict(kinematics_id=identity, gripper_id='gloria_m', targets=[{}], current_joints={'j': 0},
            scene_id=scene['scene_id'], session_id='best-effort', return_best_effort=True,
            position_tolerance_m=.03, rotation_tolerance_rad=.2)
        with patch.object(self.app.state.backend, 'ik', solve):
            response = self.client.post('/v1/ik', json=payload)
        self.assertEqual(response.status_code, 200, response.text)
        row = response.json()['solutions'][0]
        self.assertFalse(row['success'])
        self.assertIsNone(row['joints'])
        self.assertEqual(row['best_effort'], candidate)
        for key in ('position_tolerance_m', 'rotation_tolerance_rad'):
            self.assertEqual(self.client.post('/v1/ik', json=payload | {key: -1}).status_code, 422)

    def test_trajectory_batch_contract_order_and_scene_isolation(self):
        identity, _ = self.register()
        body = {'kinematics_id': identity, 'gripper_id': 'gloria_m',
            'current_joints': {'j': 0}, 'final_poses': [{}, {'position': [1, 0, 0]}]}
        response = self.client.post('/v1/trajectory/batch', json=body)
        self.assertEqual(response.status_code, 200, response.text)
        rows = response.json()['trajectories']
        self.assertEqual([r['index'] for r in rows], [0, 1])
        self.assertTrue(all(r['success'] for r in rows))
        self.assertTrue(all(r['request_id'] == response.json()['request_id'] for r in rows))
        for poses in ([], [{}] * 65):
            self.assertEqual(self.client.post('/v1/trajectory/batch', json=body | {'final_poses': poses}).status_code, 422)
        self.assertEqual(self.client.post('/v1/trajectory/batch', json=body | {'final_pose': {}}).status_code, 422)
        scene = self.client.post('/v1/scenes', json={'session_id': 'a', 'obstacles': []}).json()
        self.assertEqual(self.client.post('/v1/trajectory/batch', json=body | {
            'scene_id': scene['scene_id'], 'session_id': 'b'}).status_code, 404)

    def test_trajectory_defaults_truncation_and_scene_isolation(self):
        identity, _ = self.register()
        payload = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'current_joints': {'j': 0}, 'final_pose': {}}
        response = self.client.post('/v1/trajectory', json=payload)
        self.assertEqual(response.status_code, 200, response.text)
        result = response.json()
        self.assertTrue(result['success'])
        self.assertEqual(result['control_frequency'], 10.)
        self.assertEqual(result['max_joint_angle_target_change'], 2.)
        self.assertEqual(result['total_steps'], 5)

        self.assertFalse(result['truncated'])
        self.assertEqual(result['action_chunk'][-1], {'j': 1.})
        self.assertIn('source_fingerprint', result)
        result = self.client.post('/v1/trajectory', json=payload | {'chunks': 2}).json()
        self.assertEqual(len(result['action_chunk']), 2)
        self.assertTrue(result['truncated'])
        scene = self.client.post('/v1/scenes', json={'session_id': 'a', 'obstacles': [
            {'kind': 'box', 'name': 'block', 'dimensions': [1, 1, 1]}]}).json()
        collision = self.client.post('/v1/trajectory', json=payload | {'scene_id': scene['scene_id'], 'session_id': 'a'}).json()
        self.assertFalse(collision['success'])
        self.assertEqual(collision['action_chunk'], [])
        self.assertEqual(collision['scene_revision'], scene['revision'])
        self.assertEqual(self.client.post('/v1/trajectory', json=payload | {
            'scene_id': scene['scene_id'], 'session_id': 'b'}).status_code, 404)
        self.assertTrue(self.client.post('/v1/trajectory', json=payload).json()['success'])
        self.assertIsNone(self.app.state.backend.scenes_seen[-1])

    def test_continuation_http_contract_and_order(self):
        identity, _ = self.register()
        common = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'current_joints': {'j': 0}}
        sequences = [[{'position': [0, 0, .04]}, {}], [{'position': [1, 0, .04]}]]
        response = self.client.post('/v1/trajectory/batch', json=common | {
            'final_poses': [{}, {}], 'continuation_pose_sequences': sequences})
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(self.app.state.backend.continuations_seen,
                         [[Pose(**pose) for pose in sequence] for sequence in sequences])
        response = self.client.post('/v1/trajectory', json=common | {
            'final_pose': {}, 'continuation_poses': sequences[0]})
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(self.app.state.backend.continuations_seen[-1], [Pose(**pose) for pose in sequences[0]])
        for invalid in ([[{}]], [[], [{}]], [[{}] * 9, [{}]]):
            response = self.client.post('/v1/trajectory/batch', json=common | {
                'final_poses': [{}, {}], 'continuation_pose_sequences': invalid})
            self.assertEqual(response.status_code, 422)

    def test_live_trajectory_schema_passes_client_compatibility_check(self):
        from unittest.mock import patch
        from manipulation_tools.client import Client, Result

        response = self.client.get('/openapi.json')
        self.assertEqual(response.status_code, 200)
        with patch.object(Client, 'request', return_value=Result(
                response.headers['X-Request-ID'], {}, response.json())) as request:
            Client().check_trajectory_support()
        request.assert_called_once_with('GET', '/openapi.json')

    def test_trajectory_invalid_inputs_and_stale_sources(self):
        identity, _ = self.register()
        payload = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'current_joints': {'j': 0}, 'final_pose': {}}
        for invalid in ({'control_frequency': 0}, {'chunks': 0}, {'chunks': 4097},
                {'max_joint_angle_target_change': -1}, {'scene_id': 'foreign'},
                {'current_pose': {'quaternion_wxyz': [0, 0, 0, 0]}}):
            with self.subTest(invalid=invalid):
                self.assertEqual(self.client.post('/v1/trajectory', json=payload | invalid).status_code, 422)
        for invalid in ({'current_joints': {}}, {'current_joints': {'j': 10}}, {'gripper_id': 'franka_panda'}):
            self.assertEqual(self.client.post('/v1/trajectory', json=payload | invalid).status_code, 400)
        (self.root/'robot.urdf').write_text(URDF+'<!-- stale -->')
        self.assertEqual(self.client.post('/v1/trajectory', json=payload).status_code, 409)

    def test_bad_input_and_versions(self):
        for payload in ({}, {'gripper_id': 'gloria_m', 'points': [[0, 0, 0]]*32, 'scene_id': 'unsupported'}):
            response = self.client.post('/v1/grasps', json=payload)
            self.assertEqual(response.status_code, 422)
            self.assertEqual(response.json()['error']['code'], 'malformed_input')
            self.assertIn('request_id', response.json())
        identity, _ = self.register()
        response = self.client.post('/v1/ik', json={'kinematics_id': identity, 'gripper_id': 'gloria_m', 'targets': [{}], 'current_joints': {'wrong': 0}})
        self.assertEqual(response.status_code, 400)
        self.assertIn('versions', self.client.get('/health/live').json())

    def test_yaml_relative_root_and_client(self):
        from unittest.mock import patch
        from manipulation_tools.client import Client
        identity, spec = self.register()
        directory = self.root/'configuration'
        directory.mkdir()
        config = directory/'robot.yaml'
        import yaml
        config.write_text(yaml.safe_dump(spec | {'asset_root': '..'}))
        response = self.client.post('/v1/kinematics', json={'config_path': str(config)})
        self.assertEqual(response.status_code, 202, response.text)
        self.assertEqual(response.json()['kinematics_id'], identity)
        with patch.object(Client, 'request') as request:
            Client().register_file(config)
            request.assert_called_once_with('POST', '/v1/kinematics', {'config_path': str(config)})
        config.write_text('asset_root: [invalid')
        self.assertEqual(self.client.post('/v1/kinematics', json={'config_path': str(config)}).status_code, 400)
        config.unlink()
        self.assertEqual(self.client.post('/v1/kinematics', json={'config_path': str(config)}).status_code, 400)
        self.assertEqual(self.client.post('/v1/kinematics', json={'config_path': 'relative.yaml'}).status_code, 400)

    def test_local_paths_and_mesh_versions(self):
        identity, spec = self.register()
        for urdf in ('../outside.urdf', '/absolute.urdf', 'missing.urdf'):
            response = self.client.post('/v1/kinematics', json=spec | {'urdf': urdf})
            self.assertEqual(response.status_code, 400, response.text)
        self.assertEqual(self.client.post('/v1/kinematics', json=spec | {'asset_root': '.'}).status_code, 400)
        assets = self.root/'assets'
        assets.mkdir()
        (assets/'mesh.obj').write_text('v 0 0 0')
        robots = assets/'robots'
        robots.mkdir()
        urdf = robots/'robot.urdf'
        urdf.write_text(URDF.replace('<box size=".1 .1 .1"/>', '<mesh filename="../mesh.obj"/>'))
        local = spec | {'asset_root': str(assets), 'urdf': 'robots/robot.urdf'}
        first = self.client.post('/v1/kinematics', json=local)
        self.assertEqual(first.status_code, 202, first.text)
        record = first.json()
        self.assertIn('source_fingerprint', record)
        (assets/'mesh.obj').write_text('v 1 0 0')
        second = self.client.post('/v1/kinematics', json=local)
        self.assertEqual(second.status_code, 202, second.text)
        self.assertNotEqual(second.json()['kinematics_id'], record['kinematics_id'])
        (assets/'mesh.obj').unlink()
        self.assertEqual(self.client.post('/v1/kinematics', json=local).status_code, 400)
        (assets/'mesh.obj').symlink_to(self.root/'robot.urdf')
        self.assertEqual(self.client.post('/v1/kinematics', json=local).status_code, 400)

    def test_stale_robot_and_scene_sources(self):
        identity, _ = self.register()
        payload = {'kinematics_id': identity, 'gripper_id': 'gloria_m', 'targets': [{}], 'current_joints': {'j': 0}}
        response = self.client.post('/v1/ik', json=payload)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertIn('source_fingerprint', response.json())
        mesh = self.root/'desk.obj'
        mesh.write_text('v 0 0 0')
        scene_spec = {'session_id': 'a', 'obstacles': [{'name': 'desk', 'kind': 'mesh', 'asset_root': str(self.root), 'mesh': mesh.name}]}
        scene_response = self.client.post('/v1/scenes', json=scene_spec)
        self.assertEqual(scene_response.status_code, 201, scene_response.text)
        scene = scene_response.json()
        mesh.write_text('v 1 0 0')
        response = self.client.post('/v1/ik', json=payload | {'scene_id': scene['scene_id'], 'session_id': 'a'})
        self.assertEqual(response.status_code, 409, response.text)
        self.assertEqual(response.json()['error']['code'], 'source_changed')
        recreated = self.client.post('/v1/scenes', json=scene_spec).json()
        self.assertNotEqual(scene['scene_id'], recreated['scene_id'])
        (self.root/'robot.urdf').write_text(URDF.replace('upper="2"', 'upper="1"'))
        response = self.client.post('/v1/ik', json=payload)
        self.assertEqual(response.status_code, 409, response.text)
        self.assertEqual(response.json()['error']['code'], 'source_changed')
        self.assertEqual(self.client.get('/health/ready').status_code, 200)

    def test_persistence_and_retirement_preserve_sources(self):
        identity, _ = self.register()
        mesh = self.root/'desk.obj'
        mesh.write_text('v 0 0 0')
        scene = self.client.post('/v1/scenes', json={'session_id': 'a', 'obstacles': [
            {'name': 'desk', 'kind': 'mesh', 'asset_root': str(self.root), 'mesh': mesh.name}]}).json()
        storage = Storage(self.root/'data/service', Runtime())
        self.assertEqual(storage.robot(identity, ready=True)['status'], 'ready')
        self.assertEqual(storage.scene(scene['scene_id'], 'a')['scene_id'], scene['scene_id'])
        self.assertEqual(self.client.delete('/v1/kinematics/'+identity).status_code, 200)
        self.assertEqual(self.client.delete('/v1/scenes/'+scene['scene_id'], params={'session_id': 'a'}).status_code, 200)
        self.assertTrue((self.root/'robot.urdf').is_file())
        self.assertTrue(mesh.is_file())
        self.assertFalse((self.root/'data/service/artifacts').exists())

    def test_queued_preparation_rechecks_files(self):
        _, spec = self.register()
        started, release = threading.Event(), threading.Event()
        def blocked():
            started.set()
            release.wait(5)
        self.app.state.worker.submit(blocked, 10)
        self.assertTrue(started.wait(1))
        try:
            response = self.client.post('/v1/kinematics', json=spec | {'default_joints': {'j': 0.5}})
            self.assertEqual(response.status_code, 202, response.text)
            identity = response.json()['kinematics_id']
            (self.root/'robot.urdf').write_text(URDF+'<!-- changed while queued -->')
        finally:
            release.set()
        for _ in range(100):
            status = self.client.get('/v1/kinematics/'+identity).json()
            if status['status'] == 'failed':
                break
            time.sleep(.001)
        self.assertEqual(status['status'], 'failed')
        self.assertIn('Asset changed', status['diagnostics'])
        self.assertEqual(self.client.get('/health/ready').status_code, 200)

    def test_solve_rechecks_files_after_native_work(self):
        identity, _ = self.register()
        original = self.app.state.backend.ik
        def mutate(request, record, scene):
            result = original(request, record, scene)
            (self.root/'robot.urdf').unlink()
            return result
        self.app.state.backend.ik = mutate
        response = self.client.post('/v1/ik', json={'kinematics_id': identity, 'gripper_id': 'gloria_m',
            'targets': [{}], 'current_joints': {'j': 0}})
        self.assertEqual(response.status_code, 409, response.text)
        self.assertEqual(response.json()['error']['code'], 'source_changed')
        self.assertEqual(self.client.get('/health/ready').status_code, 200)

    def test_config_and_quaternions(self):
        self.config.write_text(self.config.read_text()+'runtime:\n    queue_capacity: 2\n')
        self.assertEqual(load_runtime(self.config).queue_capacity, 2)
        self.assertEqual(load_paths(self.config).data_dir, self.root/'data')
        self.config.write_text(self.config.read_text()+'    mystery: 1\n')
        with self.assertRaises(ValueError):
            load_paths(self.config)
        for quaternion in ([0, 0, 0, 0], [float('nan'), 0, 0, 0], [2, 0, 0, 0]):
            with self.assertRaises(ValidationError):
                Pose(quaternion_wxyz=quaternion)
