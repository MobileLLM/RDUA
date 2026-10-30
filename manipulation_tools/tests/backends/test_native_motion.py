"""Native preparation, IK, and motion regressions using CPU substitutes."""
from types import SimpleNamespace
from pathlib import Path
import tempfile
import sys
import unittest
from unittest.mock import Mock, patch

try:
    import torch
except ImportError:
    torch = None

from manipulation_tools.backends.native import NativeBackend
from manipulation_tools.contracts import IK, Trajectory, TrajectoryBatch
from pydantic import ValidationError


class Joints:
    def __init__(self, position, joint_names=None):
        self.position = position

    @classmethod
    def from_position(cls, position, joint_names=None):
        return cls(position, joint_names)

    def reorder(self, names):
        return self


@unittest.skipIf(torch is None, 'optional torch dependency is unavailable')
class NativeBatchTests(unittest.TestCase):
    def setUp(self):
        self.backend = NativeBackend(None, None, None)
        self.record = {'spec': {'tool_link': 'tool', 'locked_joints': {}, 'active_joints': ['j']}}
        self.common = {'kinematics_id': 'robot', 'gripper_id': 'gloria_m', 'current_joints': {'j': .1}}

    def test_solver_and_planner_keep_native_self_collision_enabled(self):
        backend = NativeBackend(None, SimpleNamespace(solver_cache=2), SimpleNamespace(root=Path('/tmp')))
        backend._planning_robot = Mock(return_value={'robot_cfg': 'padded robot'})
        costs = []

        def rollout():
            cost = Mock()
            costs.append(cost)
            return SimpleNamespace(get_cost_manager_configs=lambda: [cost])

        solver_config = SimpleNamespace(core_cfg=SimpleNamespace(metrics_rollout_config=rollout()))
        planner_config = SimpleNamespace(
            ik_solver_config=SimpleNamespace(core_cfg=SimpleNamespace(metrics_rollout_config=rollout())),
            trajopt_solver_config=SimpleNamespace(core_cfg=SimpleNamespace(metrics_rollout_config=rollout())),
            graph_planner_config=SimpleNamespace(rollout_config=rollout()))
        ik_factory = Mock(return_value=solver_config)
        planner_factory = Mock(return_value=planner_config)
        modules = {
            'curobo.inverse_kinematics': SimpleNamespace(InverseKinematics=Mock(),
                InverseKinematicsCfg=SimpleNamespace(create=ik_factory)),
            'curobo.motion_planner': SimpleNamespace(MotionPlanner=Mock(),
                MotionPlannerCfg=SimpleNamespace(create=planner_factory)),
        }
        with patch.dict(sys.modules, modules):
            backend._solver({'kinematics_id': 'robot'}, 2)
            backend._planner({'kinematics_id': 'robot'}, 20)
        for factory in (ik_factory, planner_factory):
            self.assertIs(factory.call_args.kwargs['self_collision_check'], True)
            self.assertEqual(factory.call_args.kwargs['robot'], {'robot_cfg': 'padded robot'})
        for cost in costs:
            cost.disable_self_collision.assert_not_called()

    def test_cached_robot_config_gains_self_clearance_without_changing_scene_spheres(self):
        import yaml
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root/'robots'/'robot'/'robot.yml'
            path.parent.mkdir(parents=True)
            document = {'robot_cfg': {'kinematics': {
                'collision_link_names': ['a', 'b'], 'collision_sphere_buffer': 0.,
                'self_collision_buffer': {'a': .01, 'b': 0.}}}}
            path.write_text(yaml.safe_dump(document))
            backend = NativeBackend(None, None, SimpleNamespace(root=root))
            kin = backend._planning_robot({'kinematics_id': 'robot'})['robot_cfg']['kinematics']
            self.assertEqual(kin['self_collision_buffer'], {'a': .01, 'b': .005})
            self.assertEqual(kin['collision_sphere_buffer'], 0.)
            self.assertEqual(yaml.safe_load(path.read_text()), document)

    def test_batch_dispatches_one_solve_with_repeated_measured_state(self):
        solver = Mock()
        solver.kinematics.joint_names = ['j']
        self.backend._solver = Mock(return_value=solver)
        self.backend.world = Mock(return_value='world')
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        request = IK(**self.common, targets=[{'position': [i, 0, 0]} for i in range(3)])
        with patch.dict(sys.modules, {'curobo.types': types}), patch.object(torch, 'tensor', cpu_tensor):
            self.backend._batch_ik(request, self.record, None, request.targets)
        self.backend._solver.assert_called_once_with(self.record, 3, seed=None)
        solver.solve_pose.assert_called_once()
        args, kwargs = solver.solve_pose.call_args
        self.assertEqual(args[0].position.tolist(), [[0., 0., 0.], [1., 0., 0.], [2., 0., 0.]])
        torch.testing.assert_close(kwargs['current_state'].position, tensor([[.1], [.1], [.1]]))

    def test_ik_failure_does_not_poison_other_rows(self):
        goal = SimpleNamespace(position=torch.zeros(3, 3), quaternion=torch.tensor([[1., 0, 0, 0]] * 3))
        actual = SimpleNamespace(position=torch.zeros(3, 1, 3), quaternion=goal.quaternion.reshape(3, 1, 4))
        solver = Mock()
        solver.kinematics.joint_names = ['j']
        solver.kinematics.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = actual
        result = SimpleNamespace(js_solution=Joints(torch.tensor([[[.1]], [[.2]], [[.3]]])),
            success=torch.tensor([[True], [False], [True]]))
        self.backend._batch_ik = Mock(return_value=(solver, goal, result))
        output = self.backend.ik(IK(**self.common, targets=[{}] * 3), self.record, None)
        rows = output['solutions']
        self.assertEqual([r['index'] for r in rows], [0, 1, 2])
        self.assertEqual([r['success'] for r in rows], [True, False, True])
        self.assertIsNone(rows[1]['joints'])
        self.assertAlmostEqual(rows[2]['joints']['j'], .3)

    def test_best_effort_ik_ranks_feasible_seeds_and_returns_world_pose(self):
        from manipulation_tools.contracts import Solution
        goal = SimpleNamespace(position=torch.zeros(3, 3, dtype=torch.float64),
            quaternion=torch.tensor([[1., 0, 0, 0]] * 3, dtype=torch.float64))
        distances = torch.tensor([[.001, .035, .02], [.001, .01, .1], [.0005, .03, .04]], dtype=torch.float64)
        angles = torch.tensor([[0., .02, .08], [.2, .05, 0.], [.001, .1, .1]], dtype=torch.float64)
        positions = torch.zeros(3, 3, 3, dtype=torch.float64)
        positions[:, :, 0] = distances
        quaternions = torch.zeros(3, 3, 4, dtype=torch.float64)
        quaternions[:, :, 0] = torch.cos(angles / 2)
        quaternions[:, :, 3] = torch.sin(angles / 2)
        solver = Mock()
        solver.kinematics.joint_names = ['j']
        solver.kinematics.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = SimpleNamespace(
            position=positions, quaternion=quaternions)
        result = SimpleNamespace(js_solution=Joints(torch.arange(9, dtype=torch.float64).reshape(3, 3, 1) / 10),
            success=torch.tensor([[False] * 3, [False] * 3, [True, False, False]]),
            feasible=torch.tensor([[False, True, True], [False] * 3, [True] * 3]))
        self.backend._batch_ik = Mock(return_value=(solver, goal, result))
        self.backend._collision_geometry = Mock(return_value={})
        scene = {'scene_id': 'scene', 'revision': 'v1'}
        request = IK(**self.common, targets=[{}] * 3, return_best_effort=True,
            position_tolerance_m=.05, rotation_tolerance_rad=.1,
            world_from_base={'position': [1, 2, 3], 'quaternion_wxyz': [2**-.5, 0, 0, 2**-.5]})
        output = self.backend.ik(request, self.record, scene)
        self.assertEqual(self.backend._batch_ik.call_args.kwargs['return_seeds'], 32)
        rows = output['solutions']
        for row in rows:
            Solution(**row)
        self.assertEqual([r['success'] for r in rows], [False, False, True])
        self.assertIsNone(rows[0]['joints'])
        candidate = rows[0]['best_effort']
        self.assertAlmostEqual(candidate['joints']['j'], .1)
        self.assertAlmostEqual(candidate['position_error_m'], .035)
        self.assertAlmostEqual(candidate['rotation_error_rad'], .02)
        self.assertTrue(candidate['feasible'])
        self.assertEqual(candidate['collision_status'], 'clear')
        torch.testing.assert_close(torch.tensor(candidate['pose_world']['position']), torch.tensor([1., 2.035, 3.]))
        expected_angle = torch.tensor(torch.pi / 2 + .02, dtype=torch.float64)
        expected_q = torch.tensor([torch.cos(expected_angle / 2), 0, 0, torch.sin(expected_angle / 2)])
        torch.testing.assert_close(torch.tensor(candidate['pose_world']['quaternion_wxyz'], dtype=torch.float64), expected_q)
        self.assertFalse(rows[1]['best_effort']['feasible'])
        self.assertEqual(rows[1]['best_effort']['collision_status'], 'no_valid_solution')
        self.assertAlmostEqual(rows[1]['best_effort']['joints']['j'], .4)
        self.assertAlmostEqual(rows[2]['joints']['j'], .6)

        # A nonfinite seed is skipped without losing a finite candidate for that target.
        result.js_solution.position[0, 1, 0] = float('nan')
        output = self.backend.ik(request, self.record, scene)
        self.assertAlmostEqual(output['solutions'][0]['best_effort']['joints']['j'], .2)

    def test_ik_seeds_include_measured_and_nominal_for_each_batch_row(self):
        current = Joints(torch.tensor([[.2, .3], [.4, .5]]))
        record = {'spec': {'default_joints': {'b': 1., 'a': 2.}, 'locked_joints': {}}}
        seeds = self.backend._ik_seeds(current, ['a', 'b'], record)
        torch.testing.assert_close(seeds[:, 0], current.position)
        torch.testing.assert_close(seeds[:, 1], torch.tensor([[2., 1.], [2., 1.]]))
        torch.testing.assert_close(current.position, torch.tensor([[.2, .3], [.4, .5]]))

    def test_trajectory_batch_shares_ik_and_keeps_independent_starts(self):
        result = SimpleNamespace(js_solution=Joints(torch.tensor([[[.2], [.3]], [[.4], [.5]]])),
            success=torch.tensor([[False, True], [True, False]]))
        self.backend._batch_ik = Mock(return_value=(None, None, result))
        self.backend._planner = Mock(return_value=SimpleNamespace(kinematics=SimpleNamespace(joint_names=['j'])))
        self.backend.trajectory = Mock(return_value={'success': True})
        request = TrajectoryBatch(**self.common, final_poses=[{}, {'position': [1, 0, 0]}],
                                  approach_poses=[{'position': [0, 0, -.1]}, {'position': [1, 0, -.1]}])
        output = self.backend.trajectory_batch(request, self.record, None)
        self.assertEqual(self.backend._batch_ik.call_count, 2)
        self.assertEqual(self.backend._batch_ik.call_args_list[0].args[3], request.approach_poses)
        self.assertEqual([r['index'] for r in output['trajectories']], [0, 1])
        calls = self.backend.trajectory.call_args_list
        self.assertEqual([c.args[0].current_joints for c in calls], [{'j': .1}, {'j': .1}])
        self.assertEqual([c.args[0].approach_pose for c in calls], request.approach_poses)
        torch.testing.assert_close(calls[0].kwargs['candidates'], torch.tensor([[.3]]))
        torch.testing.assert_close(calls[1].kwargs['candidates'], torch.tensor([[.4]]))
        self.backend._batch_ik.reset_mock()
        self.backend.trajectory_batch(request.model_copy(update={'cartesian': True}), self.record, None)
        self.backend._batch_ik.assert_not_called()

    def test_batch_rejects_contact_without_attempting_pregrasp_continuation(self):
        contact = SimpleNamespace(success=torch.tensor([[False], [True]]))
        pregrasp = SimpleNamespace(js_solution=Joints(torch.tensor([[[.2]], [[.3]]])),
                                  success=torch.tensor([[True], [True]]))
        self.backend._batch_ik = Mock(side_effect=[(None, None, contact), (None, None, pregrasp)])
        self.backend._planner = Mock(return_value=SimpleNamespace(kinematics=SimpleNamespace(joint_names=['j'])))
        self.backend.trajectory = Mock(return_value={'success': False})
        request = TrajectoryBatch(**self.common, final_poses=[{}, {}], approach_poses=[{}, {}])
        self.backend.trajectory_batch(request, self.record, None)
        calls = self.backend.trajectory.call_args_list
        self.assertIn('contact endpoint', calls[0].kwargs['endpoint_failure'])
        self.assertIsNone(calls[1].kwargs['endpoint_failure'])

    def test_empty_batch_ik_skips_expensive_planner_fallback(self):
        planner = Mock()
        planner.kinematics.joint_names = ['j']
        self.backend._planner = Mock(return_value=planner)
        self.backend.world = Mock(return_value=None)
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        with patch.dict(sys.modules, {'curobo.types': types}), patch.object(torch, 'tensor', cpu_tensor):
            result = self.backend.trajectory(Trajectory(**self.common, final_pose={}), self.record, None,
                                             candidates=torch.empty((0, 1)))
        self.assertFalse(result['success'])
        self.assertEqual(result['action_chunk'], [])
        self.assertIn('endpoint', result['failure_reason'])
        planner.plan_pose.assert_not_called()

    def test_pregrasp_rejects_nearest_branch_that_cannot_continue(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'robot.urdf').write_text(
                '<robot><joint name="j" type="revolute" /></robot>')
            record = {'spec': {'asset_root': directory, 'urdf': 'robot.urdf'},
                      'limits': {'j': [-3, 3]}}
            planner = Mock()
            planner.graph_planner.check_samples_feasibility.side_effect = lambda path: torch.ones(
                len(path), dtype=torch.bool)
            current = Joints(torch.tensor([[0.]]))
            candidates = torch.tensor([[.1], [.2]])
            path = self.backend._direct_path(planner, None, current, ['j'], record,
                candidates=candidates, continuation=lambda target: target[0] > .15)
            self.assertAlmostEqual(path[-1, 0].item(), .2)
            self.assertIsNone(self.backend._direct_path(planner, None, current, ['j'], record,
                candidates=candidates, continuation=lambda target: False))

    def test_duplicate_ik_seeds_do_not_repeat_a_failed_continuation(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'robot.urdf').write_text('<robot><joint name="j" type="revolute" /></robot>')
            record = {'spec': {'asset_root': directory, 'urdf': 'robot.urdf'}, 'limits': {'j': [-3, 3]}}
            planner = Mock()
            planner.graph_planner.check_samples_feasibility.side_effect = lambda path: torch.ones(len(path), dtype=torch.bool)
            continuation = Mock(side_effect=lambda target: target[0] > .15)
            path = self.backend._direct_path(planner, None, Joints(torch.tensor([[0.]])), ['j'], record,
                candidates=torch.tensor([[.1], [.10001], [.2]]), continuation=continuation)
            self.assertAlmostEqual(path[-1].item(), .2)
            self.assertEqual(continuation.call_count, 2)
            self.backend._planning_deadline = 0
            self.assertIsNone(self.backend._direct_path(planner, None, Joints(torch.tensor([[0.]])), ['j'], record,
                candidates=torch.tensor([[.2]])))

    def test_batch_shares_one_search_deadline(self):
        self.backend.trajectory = Mock(return_value={'success': False})
        request = TrajectoryBatch(**self.common, final_poses=[{}, {}], cartesian=True)
        self.backend.trajectory_batch(request, self.record, None)
        deadlines = [call.kwargs['deadline'] for call in self.backend.trajectory.call_args_list]
        self.assertEqual(deadlines[0], deadlines[1])

    def test_batch_success_avoids_unnecessary_optimizer_fallback(self):
        result = SimpleNamespace(js_solution=Joints(torch.tensor([[[.2]], [[.3]]])),
            success=torch.tensor([[True], [True]]))
        self.backend._batch_ik = Mock(return_value=(None, None, result))
        self.backend._planner = Mock(return_value=SimpleNamespace(kinematics=SimpleNamespace(joint_names=['j'])))
        visits = []

        def trajectory(query, record, scene, allow_optimizer=True, **kwargs):
            index = int(query.final_pose.position[0])
            visits.append((index, allow_optimizer))
            return {'success': index == 1}

        self.backend.trajectory = trajectory
        request = TrajectoryBatch(**self.common, final_poses=[{}, {'position': [1, 0, 0]}])
        output = self.backend.trajectory_batch(request, self.record, None)
        self.assertEqual(visits, [(0, False), (1, False)])
        self.assertEqual([row['success'] for row in output['trajectories']], [False, True])
        self.assertEqual([row['index'] for row in output['trajectories']], [0, 1])

    def test_batch_defers_optimizer_until_all_direct_paths_fail(self):
        result = SimpleNamespace(js_solution=Joints(torch.tensor([[[.2]], [[.3]]])),
            success=torch.tensor([[True], [True]]))
        self.backend._batch_ik = Mock(return_value=(None, None, result))
        self.backend._planner = Mock(return_value=SimpleNamespace(kinematics=SimpleNamespace(joint_names=['j'])))
        self.backend.trajectory = Mock(side_effect=[{'success': False}] * 4)
        request = TrajectoryBatch(**self.common, final_poses=[{}, {}])
        self.backend.trajectory_batch(request, self.record, None)
        calls = self.backend.trajectory.call_args_list
        self.assertEqual([call.kwargs.get('allow_optimizer', True) for call in calls], [False, False, True, True])

    def test_joint_route_uses_short_detour_but_cartesian_cannot(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'robot.urdf').write_text(
                '<robot><joint name="a" type="revolute" /><joint name="b" type="revolute" /></robot>')
            record = {'spec': {'asset_root': directory, 'urdf': 'robot.urdf',
                               'default_joints': {'a': 0., 'b': 1.}},
                      'limits': {'a': [-3, 3], 'b': [-3, 3]}}
            planner = Mock()

            def feasible(path):
                return ~((path[:, 0] > .4) & (path[:, 0] < .6)
                         & (path[:, 1] > .4) & (path[:, 1] < .6))

            planner.graph_planner.check_samples_feasibility.side_effect = feasible
            current = Joints(torch.tensor([[0., 0.]]))
            candidates = torch.tensor([[1., 1.]])
            path = self.backend._direct_path(planner, None, current, ['a', 'b'], record,
                                              candidates=candidates)
            self.assertTrue(feasible(path).all())
            torch.testing.assert_close(path[0], current.position[0])
            torch.testing.assert_close(path[-1], candidates[0])
            self.assertFalse(((path == torch.tensor([0., 1.])).all(dim=1)).any())
            self.assertIsNone(self.backend._direct_path(planner, None, current, ['a', 'b'], record,
                candidates=candidates, max_joint_jump=2.))
            self.assertIsNone(self.backend._direct_path(planner, None, current, ['a', 'b'], record,
                candidates=candidates, continuation=lambda target: False))

    def test_batch_requires_one_approach_per_target(self):
        with self.assertRaises(ValidationError):
            TrajectoryBatch(**self.common, final_poses=[{}, {}], approach_poses=[{}])

    def test_continuation_batch_dispatch_and_validation(self):
        sequence = [[{'position': [0, 0, .1]}, {'position': [1, 0, .1]}], [{}]]
        request = TrajectoryBatch(**self.common, final_poses=[{}, {}],
                                  continuation_pose_sequences=sequence, cartesian=True)
        self.backend.trajectory = Mock(return_value={'success': True})
        self.backend.trajectory_batch(request, self.record, None)
        for index, call in enumerate(self.backend.trajectory.call_args_list):
            self.assertEqual(call.args[0].continuation_poses, request.continuation_pose_sequences[index])
        for invalid in ([[{}]], [[{}], []], [[{}] * 9, [{}]]):
            with self.subTest(invalid=invalid), self.assertRaises(ValidationError):
                TrajectoryBatch(**self.common, final_poses=[{}, {}], continuation_pose_sequences=invalid)

    def test_continuation_selects_a_branch_for_the_whole_sequence_without_executing_it(self):
        planner = Mock()
        planner.kinematics.joint_names = ['j']
        planner.graph_planner.check_samples_feasibility.side_effect = lambda path: torch.ones(len(path), dtype=torch.bool)
        planner.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = SimpleNamespace(
            position=torch.zeros(1, 3), quaternion=torch.tensor([[1., 0, 0, 0]]))
        self.backend._planner = Mock(return_value=planner)
        self.backend.world = Mock(return_value=None)
        visits = []

        def cartesian(planner, goal, current, names, record):
            start = current.position.item()
            step = goal.position[0, 2].item()
            visits.append((start, step))
            if start == 11. and step == 2.:
                return None
            return torch.tensor([[start], [start + 10.]])

        def direct(*args, continuation=None, **kwargs):
            for branch in (1., 2.):
                if continuation(torch.tensor([branch])):
                    return torch.tensor([[.1], [branch]])

        self.backend._cartesian_path = cartesian
        self.backend._direct_path = direct
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        request = Trajectory(**self.common, final_pose={},
                             continuation_poses=[{'position': [0, 0, 1]}, {'position': [0, 0, 2]}])
        with patch.dict(sys.modules, {'curobo.types': types}), patch.object(torch, 'tensor', cpu_tensor):
            result = self.backend.trajectory(request, self.record, None)
        self.assertTrue(result['success'])
        self.assertEqual(visits, [(1., 1.), (11., 2.), (2., 1.), (12., 2.)])
        self.assertEqual(result['action_chunk'][-1], {'j': 2.})

    def test_cartesian_refines_failed_intervals_and_never_uses_joint_detours(self):
        planner = Mock()
        planner.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = SimpleNamespace(
            position=torch.zeros(1, 3), quaternion=torch.tensor([[1., 0, 0, 0]]))
        visits = []

        def direct(planner, goal, current, names, record, max_joint_jump=None):
            self.assertEqual(max_joint_jump, .4)
            target = goal.position[0, 0].item()
            start = current.position.item()
            visits.append((start, target))
            return None if abs(target - start) > .01 else torch.tensor([[start], [target]])

        self.backend._direct_path = direct
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        goal = SimpleNamespace(position=tensor([[.03, 0, 0]]), quaternion=tensor([[1., 0, 0, 0]]))
        with patch.dict(sys.modules, {'curobo.types': types}), patch.object(torch, 'tensor', cpu_tensor):
            path = self.backend._cartesian_path(planner, goal, Joints(tensor([[0.]])), ['j'], self.record)
            self.assertAlmostEqual(path[-1].item(), .03)
            self.assertGreater(len(visits), 2)
            self.backend._direct_path = Mock(return_value=None)
            self.assertIsNone(self.backend._cartesian_path(planner, goal, Joints(tensor([[0.]])), ['j'], self.record))
            self.assertLess(self.backend._direct_path.call_count, 10)

    def test_scene_collision_rejects_first_ik_branch_and_tries_next(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'robot.urdf').write_text(
                '<robot><joint name="j" type="revolute" /></robot>')
            record = {'spec': {'asset_root': directory, 'urdf': 'robot.urdf'},
                      'limits': {'j': [-3, 3]}}
            planner = Mock()
            planner.graph_planner.check_samples_feasibility.side_effect = [
                torch.tensor([False]), torch.tensor([True])]
            path = self.backend._direct_path(planner, None, Joints(torch.tensor([[0.]])),
                ['j'], record, candidates=torch.tensor([[.1], [.2]]))
            self.assertAlmostEqual(path[-1, 0].item(), .2)
            self.assertEqual(planner.graph_planner.check_samples_feasibility.call_count, 2)

    def test_inaccurate_endpoint_is_rejected_before_returning_actions(self):
        planner = Mock()
        planner.kinematics.joint_names = ['j']
        planner.graph_planner.check_samples_feasibility.side_effect = lambda path: torch.ones(
            len(path), dtype=torch.bool)
        self.backend._planner = Mock(return_value=planner)
        self.backend.world = Mock(return_value=None)
        self.backend._direct_path = Mock(return_value=torch.tensor([[.1], [.2]]))
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        for error, expected in ((.004, False), (.0005, True)):
            actual = SimpleNamespace(position=tensor([[error, 0, 0]]), quaternion=tensor([[1., 0, 0, 0]]))
            planner.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = actual
            with self.subTest(error=error), patch.dict(sys.modules, {'curobo.types': types}), \
                    patch.object(torch, 'tensor', cpu_tensor):
                result = self.backend.trajectory(Trajectory(**self.common, final_pose={}), self.record, None)
            self.assertEqual(result['success'], expected)
            self.assertEqual(bool(result['action_chunk']), expected)
            self.assertEqual(result['self_collision_check'], 'enabled')
            if not expected:
                self.assertIn('endpoint misses pose tolerance', result['failure_reason'])

    def test_native_feasibility_rejection_never_returns_executable_actions(self):
        """Both planned and retimed paths must pass cuRobo collision feasibility."""
        planner = Mock()
        planner.kinematics.joint_names = ['j']
        self.backend._planner = Mock(return_value=planner)
        self.backend.world = Mock(return_value=None)
        self.backend._direct_path = Mock(return_value=torch.tensor([[.1], [.2]]))
        actual = SimpleNamespace(position=torch.zeros(1, 3), quaternion=torch.tensor([[1., 0, 0, 0]]))
        planner.compute_kinematics.return_value.tool_poses.get_link_pose.return_value = actual
        types = SimpleNamespace(Pose=lambda **kwargs: SimpleNamespace(**kwargs), JointState=Joints,
            GoalToolPose=SimpleNamespace(from_poses=lambda poses, **kwargs: poses['tool']))
        tensor = torch.tensor

        def cpu_tensor(*args, **kwargs):
            kwargs['device'] = 'cpu'
            return tensor(*args, **kwargs)

        for checks, reason in (([False], 'Planned path'), ([True, False], 'Retimed action targets')):
            planner.graph_planner.check_samples_feasibility.side_effect = [
                torch.tensor([value]) for value in checks]
            with self.subTest(reason=reason), patch.dict(sys.modules, {'curobo.types': types}), \
                    patch.object(torch, 'tensor', cpu_tensor):
                result = self.backend.trajectory(Trajectory(**self.common, final_pose={}), self.record, None)
            self.assertFalse(result['success'])
            self.assertEqual(result['action_chunk'], [])
            self.assertEqual(result['self_collision_check'], 'enabled')
            self.assertIn(reason, result['failure_reason'])
            self.assertIn('self-collision', result['failure_reason'])


class CollisionOnlyLinksTests(unittest.TestCase):
    def test_preparation_fits_links_missing_from_visual_discovery(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'robot.urdf').write_text('''<robot name="test">
    <link name="arm"><visual/><collision/></link>
    <link name="pad"><collision/></link>
    <joint name="pad_fixed" type="fixed"><parent link="arm"/><child link="pad"/></joint>
</robot>''')
            sphere = {'center': [0, 0, 0], 'radius': 0.01}
            builder = Mock()
            builder.fit_collision_spheres.return_value = {'arm': [sphere]}
            builder.refit_link_spheres.return_value = [sphere]
            builder.build.return_value = SimpleNamespace(self_collision_ignore={})

            def save(config, filename):
                path = Path(filename)
                path.parent.mkdir(parents=True)
                path.write_text('kinematics: {}\n')

            builder.save.side_effect = save
            backend = NativeBackend(None, None, SimpleNamespace(root=root))
            backend._solver = Mock()
            record = {'kinematics_id': 'test', 'spec': {
                'asset_root': str(root), 'urdf': 'robot.urdf', 'tool_link': 'arm',
                'locked_joints': {}, 'default_joints': {}, 'collision_exclusions': [],
            }}
            with patch.dict('sys.modules', {
                'curobo.robot_builder': SimpleNamespace(RobotBuilder=Mock(return_value=builder)),
                'curobo.sphere_fit': SimpleNamespace(SphereFitType=SimpleNamespace(VOXEL='voxel')),
            }):
                result = backend.prepare(record)
            builder.refit_link_spheres.assert_called_once_with(
                'pad', use_collision_mesh=True, fit_type='voxel', sphere_density=2.)
            self.assertTrue(result['collision_ready'])
            self.assertEqual(result['collision_geometry']['missing_links'], [])
            self.assertEqual(result['collision_geometry']['sphere_count'], 2)
