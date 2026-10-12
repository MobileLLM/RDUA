"""CPU checks for native batch dispatch and result indexing (requires torch)."""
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

    def test_solver_and_planner_disable_self_collision_in_feasibility_rollouts(self):
        backend = NativeBackend(None, SimpleNamespace(solver_cache=2), SimpleNamespace(root=Path('/tmp')))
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
            self.assertIs(factory.call_args.kwargs['self_collision_check'], False)
        for cost in costs:
            cost.disable_self_collision.assert_called_once_with()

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
        self.backend._solver.assert_called_once_with(self.record, 3)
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

    def test_trajectory_batch_shares_ik_and_keeps_independent_starts(self):
        result = SimpleNamespace(js_solution=Joints(torch.tensor([[[.2], [.3]], [[.4], [.5]]])),
            success=torch.tensor([[False, True], [True, False]]))
        self.backend._batch_ik = Mock(return_value=(None, None, result))
        self.backend._planner = Mock(return_value=SimpleNamespace(kinematics=SimpleNamespace(joint_names=['j'])))
        self.backend.trajectory = Mock(return_value={'success': True})
        request = TrajectoryBatch(**self.common, final_poses=[{}, {'position': [1, 0, 0]}],
                                  approach_poses=[{'position': [0, 0, -.1]}, {'position': [1, 0, -.1]}])
        output = self.backend.trajectory_batch(request, self.record, None)
        self.backend._batch_ik.assert_called_once()
        self.assertEqual([r['index'] for r in output['trajectories']], [0, 1])
        calls = self.backend.trajectory.call_args_list
        self.assertEqual([c.args[0].current_joints for c in calls], [{'j': .1}, {'j': .1}])
        self.assertEqual([c.args[0].approach_pose for c in calls], request.approach_poses)
        torch.testing.assert_close(calls[0].kwargs['candidates'], torch.tensor([[.3]]))
        torch.testing.assert_close(calls[1].kwargs['candidates'], torch.tensor([[.4]]))
        self.backend._batch_ik.reset_mock()
        self.backend.trajectory_batch(request.model_copy(update={'cartesian': True}), self.record, None)
        self.backend._batch_ik.assert_not_called()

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

    def test_batch_requires_one_approach_per_target(self):
        with self.assertRaises(ValidationError):
            TrajectoryBatch(**self.common, final_poses=[{}, {}], approach_poses=[{}])

    def test_scene_collision_rejects_first_ik_branch_and_tries_next(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory, 'robot.urdf').write_text(
                '<robot><joint name="j" type="revolute" /></robot>')
            record = {'spec': {'asset_root': directory, 'urdf': 'robot.urdf'},
                      'limits': {'j': [-3, 3]}}
            planner = Mock()
            planner.graph_planner.check_samples_feasibility.side_effect = lambda path: torch.ones(
                len(path), dtype=torch.bool)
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
            self.assertEqual(result['self_collision_check'], 'disabled')
            if not expected:
                self.assertIn('endpoint misses pose tolerance', result['failure_reason'])
