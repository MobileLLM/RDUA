"""Compiled-model preparation preserves geometry, FK, and cache separation."""

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np
from yourdfpy import URDF

from controller.tools.manipulation import MujocoRobot, prepare_robot
from controller.tools.manipulation.preparation import mujoco_static_obstacles
from manipulation_tools.contracts import SceneRequest


IDENTITY = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
XML = '''<mujoco>
    <compiler angle="radian"/>
    <worldbody>
        <geom type="plane" size="1 1 .1"/>
        <body name="fixture" pos="2 0 0">
            <geom type="box" size=".1 .2 .3"/>
            <body name="drawer"><joint name="drawer_slide" type="slide"/>
                <geom type="box" size=".1 .1 .1"/></body>
        </body>
        <body name="object"><freejoint/><geom type="sphere" size=".1"/></body>
        <body name="base" pos=".3 .2 .1">
            <geom type="box" size=".1 .1 .1" group="0"/>
            <body name="arm" pos="0 0 .2" quat=".9238795325 0 .3826834324 0">
                <joint name="hinge" axis="0 1 0" pos=".04 0 .02" range="-1 1"/>
                <geom type="capsule" size=".03 .1" group="1"/>
                <body name="hand" pos="0 0 .2">
                    <site name="tool" pos=".02 0 .03"/>
                    <body name="finger"><joint name="finger_slide" type="slide" range="0 .04"/>
                        <geom type="box" size=".01 .01 .03" group="1"/></body>
                </body>
            </body>
        </body>
    </worldbody>
</mujoco>'''


class MujocoPreparationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.model = mujoco.MjModel.from_xml_string(XML)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.robot = MujocoRobot(
            model=self.model, root_body="base", tool_site="tool",
            active_joints=["hinge"], default_joints={"hinge": 0},
            locked_joints={"finger_slide": .04},
            metadata={"gripper_id": "franka_panda", "joint_map": {"hinge": "observed_hinge"},
                      "tool_from_grasp": IDENTITY},
            world_from_base=dict(IDENTITY, position=[.3, .2, .1]), visual_groups={1},
        )

    def test_fk_visual_filter_and_cache_independent_of_live_state(self):
        first = prepare_robot(robot=self.robot, cache_dir=self.directory)
        robot = URDF.load(first.directory / "robot.urdf", load_meshes=False)
        for value in (-.6, .3):
            self.data.qpos[self.model.joint("hinge").qposadr] = value
            mujoco.mj_forward(self.model, self.data)
            robot.update_cfg({"hinge": value})
            transform = robot.get_transform("benchmark_tool", "base")
            np.testing.assert_allclose(
                transform[:3, 3] + [.3, .2, .1], self.data.site("tool").xpos, atol=1e-8)
            np.testing.assert_allclose(transform[:3, :3], self.data.site("tool").xmat.reshape(3, 3), atol=1e-8)
        second = prepare_robot(robot=self.robot, cache_dir=self.directory)
        self.assertEqual(first, second)
        moved = prepare_robot(robot=replace(self.robot, world_from_base=IDENTITY), cache_dir=self.directory)
        self.assertEqual(first.directory, moved.directory)
        self.assertNotEqual(first.placement_directory, moved.placement_directory)
        import xml.etree.ElementTree as ET
        root = ET.parse(first.directory / "robot.urdf").getroot()
        self.assertIsNone(root.find("./link[@name='base']/visual"))
        self.assertIsNotNone(root.find("./link[@name='base']/collision"))

    def test_static_scene_excludes_robot_moving_links_and_objects(self):
        obstacles = mujoco_static_obstacles(self.model, self.data, "base", self.directory)
        self.assertEqual(len(obstacles), 1)
        self.assertEqual(obstacles[0]["pose"]["position"], [2, 0, 0])
        np.testing.assert_allclose(obstacles[0]["dimensions"], [.2, .4, .6])
        SceneRequest.model_validate({"session_id": "test", "obstacles": obstacles})

    def test_rejects_undeclared_joints_and_invalid_defaults(self):
        with self.assertRaisesRegex(ValueError, "undeclared movable"):
            prepare_robot(robot=replace(self.robot, locked_joints={}), cache_dir=self.directory)
        with self.assertRaisesRegex(ValueError, "outside URDF limits"):
            prepare_robot(robot=replace(self.robot, default_joints={"hinge": 2}), cache_dir=self.directory)


if __name__ == "__main__":
    unittest.main()
