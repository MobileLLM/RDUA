"""Real contact-based pose search, including exhausted searches."""
from types import SimpleNamespace
import unittest
import mujoco
import numpy as np
from codesign.tools.initial_pose import find_initial_pose
from codesign.tools.registry import DesignTools


class InitialPoseTests(unittest.TestCase):
    def environment(self, obstacle):
        model = mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
          {obstacle}
          <body name="robot/arm"><joint name="robot/turn" type="hinge" range="-180 180"/>
          <geom type="capsule" fromto="0 0 0 1 0 0" size=".05"/></body>
          </worldbody></mujoco>''')
        data = mujoco.MjData(model)
        robot = SimpleNamespace(gripper_controls={},
            check_collisions=lambda *args, **kwargs: SimpleNamespace(contacts=[]), joints=[SimpleNamespace(
            id='turn', type='revolute', control=SimpleNamespace(motorized=True))])
        return SimpleNamespace(runtime=SimpleNamespace(model=model, data=data), robots={'arm': robot})

    def test_workspace_and_self_contacts(self):
        for name in ['workspace/block', 'robot/fixed_link']:
            with self.subTest(name=name):
                env = self.environment(f'<body name="{name}" pos=".8 0 0"><geom type="sphere" size=".15"/></body>')
                self.assertTrue(DesignTools.contacts(env.runtime.model, env.runtime.data))
                pose = find_initial_pose(env, DesignTools.contacts, seed=0)
                self.assertIsNotNone(pose)
                self.assertEqual(env.runtime.data.qpos[0], 0)
                env.runtime.data.qpos[0] = pose['arm']['turn']
                self.assertLessEqual(abs(pose['arm']['turn']), np.pi)
                self.assertEqual(DesignTools.contacts(env.runtime.model, env.runtime.data), [])

    def test_exhaustion_preserves_candidate(self):
        env = self.environment('<geom type="sphere" size="2"/>')
        self.assertIsNone(find_initial_pose(env, DesignTools.contacts, seed=0, max_attempts=20))
        self.assertEqual(env.runtime.data.qpos[0], 0)
