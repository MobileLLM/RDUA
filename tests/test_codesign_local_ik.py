"""Real MuJoCo collision gradients and redundant-chain avoidance regressions."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from codesign.tools.local_collision import CollisionAvoidance
from codesign.tools.reachability import ReachabilityTools
from codesign.tools.scene import pose_dict


class LocalAvoidanceTests(unittest.TestCase):
    def fixture(self, height=.08, other_robot=False, excluded=False):
        obstacle = ('<body name="robot/other" pos="0 0 .01"><geom type="sphere" size=".04"/></body>'
                    if other_robot else '<body name="table" pos="0 0 .05"><geom type="plane" size="1 1 .1"/></body>')
        exclusion = '<contact><exclude body1="robot/lift" body2="table"/></contact>' if excluded else ''
        model = mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
          <body name="robot/lift" pos="0 0 {height}">
            <joint name="lift" type="slide" axis="0 0 1" range="-.2 .2"/>
            <geom type="sphere" size=".05"/>
            <body name="robot/hand" pos="0 0 .3">
              <joint name="tip" type="slide" axis="0 0 1" range="-.2 .2"/>
              <geom type="sphere" size=".02"/>
            </body>
          </body>{obstacle}
        </worldbody>{exclusion}</mujoco>''')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        owner = SimpleNamespace(model=model, data=data, loaded_revision=1, args=SimpleNamespace(seed=0),
            spatial=SimpleNamespace(render=lambda *a, **kw: {'images': []}))
        tool = ReachabilityTools(owner)
        robot = SimpleNamespace(gripper_controls={'hand': SimpleNamespace(open_targets={})})
        return model, data, tool, robot

    def solve(self, tool, robot):
        p, q = tool._pose(tool.owner.model, tool.owner.data, 2)
        with patch.object(tool, '_chain', return_value=(robot, 'hand', 2, [0, 1], set())):
            return tool.validate_reachability('robot', pose=pose_dict(p, q), attempts=1, max_iterations=50)

    def test_escapes_penetration_while_preserving_tcp_without_restarts(self):
        for other_robot in (False, True):
            with self.subTest(other_robot=other_robot):
                model, data, tool, robot = self.fixture(other_robot=other_robot)
                self.assertTrue(tool._contacts(data, set(), None)[0])
                original_qpos, original_margin = data.qpos.copy(), model.geom_margin.copy()
                result = self.solve(tool, robot)
                self.assertEqual(result['status'], 'reachable', result)
                self.assertEqual(result['attempts'], 1)
                self.assertFalse(result['collisions'])
                self.assertGreater(result['joint_positions']['lift'], .024)
                self.assertLess(result['joint_positions']['tip'], -.024)
                self.assertLess(result['position_error_m'], .005)
                np.testing.assert_array_equal(data.qpos, original_qpos)
                np.testing.assert_array_equal(model.geom_margin, original_margin)

    def test_repels_nearby_table_before_penetration(self):
        model, data, tool, robot = self.fixture(height=.103)
        self.assertEqual(data.ncon, 0)
        result = self.solve(tool, robot)
        self.assertEqual(result['status'], 'reachable', result)
        self.assertGreater(result['joint_positions']['lift'], .0019)
        self.assertFalse(result['collisions'])

    def test_collision_exclusions_are_preserved(self):
        model, data, tool, robot = self.fixture(excluded=True)
        self.assertEqual(data.ncon, 0)
        result = self.solve(tool, robot)
        self.assertEqual(result['status'], 'reachable', result)
        np.testing.assert_allclose(list(result['joint_positions'].values()), 0.)

    def test_blocked_target_keeps_a_clear_candidate_and_reports_pose_error(self):
        model, data, tool, robot = self.fixture(height=.12)
        p, q = tool._pose(model, data, 2)
        # With only the lift active, reaching this target would put its link
        # through the table. The optimizer should stop near the table instead.
        with patch.object(tool, '_chain', return_value=(robot, 'hand', 2, [0], set())):
            result = tool.validate_reachability('robot', pose=pose_dict(p - [0, 0, .1], q),
                                                attempts=1, max_iterations=50)
        self.assertEqual(result['status'], 'no_solution_found', result)
        self.assertFalse(result['collisions'])
        self.assertGreater(result['position_error_m'], .05)
        self.assertIn('achieved_pose_world', result)
        self.assertTrue(result['joint_limits_satisfied'])

    def test_relative_self_collision_jacobian_matches_finite_difference(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <body name="robot/parent" pos="0 0 .2"><joint type="slide" axis="0 0 1"/>
            <geom name="a" type="sphere" size=".05"/>
            <body name="robot/child" pos="0 0 .08"><joint type="slide" axis="0 0 1"/>
              <geom name="b" type="sphere" size=".05"/>
            </body>
          </body>
        </worldbody><contact><pair geom1="a" geom2="b"/></contact></mujoco>''')
        data = mujoco.MjData(model)
        avoidance = CollisionAvoidance(model, data, np.array([0, 1]), set(), None)
        mujoco.mj_forward(avoidance.model, avoidance.data)
        errors, jac = avoidance.terms()
        self.assertEqual(jac.shape, (1, 2))
        np.testing.assert_allclose(jac[0], [0, 1], atol=1e-8)
        for joint in (0, 1):
            avoidance.data.qpos[joint] = 1e-6
            mujoco.mj_forward(avoidance.model, avoidance.data)
            perturbed, _ = avoidance.terms()
            np.testing.assert_allclose((errors - perturbed) / 1e-6, jac[:, joint], atol=1e-6)
            avoidance.data.qpos[joint] = 0

    def test_intended_surface_contact_has_no_clearance_penalty_but_penetration_does(self):
        model, data, tool, _ = self.fixture(height=.1)
        avoidance = CollisionAvoidance(model, data, np.array([0, 1]), {1}, model.body('table').id)
        mujoco.mj_forward(avoidance.model, avoidance.data)
        self.assertLess(np.max(avoidance.terms()[0], initial=0.), 1e-8)
        avoidance.data.qpos[0] = -.01
        mujoco.mj_forward(avoidance.model, avoidance.data)
        self.assertGreater(np.max(avoidance.terms()[0]), .009)


if __name__ == '__main__':
    unittest.main()
