"""The learned contact point must coincide with the physical Panda pads."""

from types import SimpleNamespace
import unittest

import mujoco
import numpy as np

from controller.tools.geometry import compose, inverse, rotation
from evaluation.workers.libero_pro import gripper_collision_boxes, panda_tool_from_grasp


class LiberoGraspCalibrationTests(unittest.TestCase):
    def test_open_hand_hulls_include_only_robot_descendants(self):
        model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
            <geom name="scene_object" type="box" size="1 1 1" pos="4 4 4"/>
            <body name="hand" pos="1 2 3">
                <body name="eef" pos="0 0 .097"><site name="tool"/></body>
                <body name="left" pos="0 0 .0524" quat=".707107 0 0 .707107">
                    <joint type="slide" axis="0 1 0" range="0 .04"/>
                    <body pos="0 .0085 .056"><geom name="left_pad" type="box"
                        size=".008 .004 .008" pos="0 -.005 -.015"/></body>
                </body>
                <body name="right" pos="0 0 .0524" quat=".707107 0 0 .707107">
                    <joint type="slide" axis="0 1 0" range="-.04 0"/>
                    <body pos="0 -.0085 .056"><geom name="right_pad" type="box"
                        size=".008 .004 .008" pos="0 .005 -.015"/></body>
                </body>
            </body></worldbody></mujoco>''')

        class Legacy:
            def __getattr__(self, name):
                return getattr(model, name)

            def body_name2id(self, name):
                return model.body(name).id

            def geom_name2id(self, name):
                return model.geom(name).id

            def site_name2id(self, name):
                return model.site(name).id

        gripper = SimpleNamespace(root_body="hand", important_geoms={
            "left_fingerpad": ["left_pad"], "right_fingerpad": ["right_pad"]})
        calibration = panda_tool_from_grasp(Legacy(), gripper, "tool")
        boxes = gripper_collision_boxes(Legacy(), gripper, "tool", calibration)
        self.assertEqual(len(boxes), 2)
        for box, x in zip(boxes, (-.0435, .0435)):
            center = (np.asarray(box["min"]) + box["max"]) / 2
            np.testing.assert_allclose(center, [x, 0, .1034], atol=1e-8)
            planes = np.asarray(box["planes"])
            self.assertTrue(np.all(planes[:, :3] @ center + planes[:, 3] < 0))

    def test_predicted_contact_matches_physical_pads_for_tilted_grasp(self):
        # Robosuite's authored pad chain: .0524 + .056 - .015 = .0934m.
        xml = '''<mujoco>
            <worldbody><body name="hand">
                <body name="eef" pos="0 0 .097"><site name="tool"/></body>
                <body name="left" pos="0 0 .0524" quat=".707107 0 0 .707107">
                    <joint name="left_slide" type="slide" axis="0 1 0"/>
                    <body pos="0 .0085 .056">
                        <geom name="left_pad" type="box" size=".008 .004 .008" pos="0 -.005 -.015"/>
                    </body>
                </body>
                <body name="right" pos="0 0 .0524" quat=".707107 0 0 .707107">
                    <joint name="right_slide" type="slide" axis="0 1 0"/>
                    <body pos="0 -.0085 .056">
                        <geom name="right_pad" type="box" size=".008 .004 .008" pos="0 .005 -.015"/>
                    </body>
                </body>
            </body></worldbody>
        </mujoco>'''
        model = mujoco.MjModel.from_xml_string(xml)
        legacy = SimpleNamespace(
            **{name: getattr(model, name) for name in (
                "geom_pos", "geom_bodyid", "body_pos", "body_quat", "body_parentid",
                "site_bodyid", "site_pos", "site_quat", "body_jntnum")},
            body_name2id=lambda name: model.body(name).id,
            geom_name2id=lambda name: model.geom(name).id,
            site_name2id=lambda name: model.site(name).id,
        )
        gripper = SimpleNamespace(root_body="hand", important_geoms={
            "left_fingerpad": ["left_pad"], "right_fingerpad": ["right_pad"],
        })
        calibration = panda_tool_from_grasp(legacy, gripper, "tool")
        np.testing.assert_allclose(calibration["position"], [0, 0, -.107], atol=1e-12)
        predicted = {
            "position": [-.052014254, .100183219, 1.037878275],
            "quaternion_wxyz": [-.093743827, .483673643, .823421937, .281510596],
        }
        tool = compose(predicted, inverse(calibration))
        expected = compose(predicted, {
            "position": [0, 0, .1034], "quaternion_wxyz": [1, 0, 0, 0],
        })["position"]
        data = mujoco.MjData(model)
        for opening in (0, .02, .04):
            data.qpos[:] = [opening, -opening]
            mujoco.mj_forward(model, data)
            actual_pad_center = np.mean(data.geom_xpos, axis=0)
            tool_to_contact = actual_pad_center - data.site_xpos[0]
            actual_world = tool["position"] + rotation(tool["quaternion_wxyz"]) @ tool_to_contact
            np.testing.assert_allclose(actual_world, expected, atol=1e-9)
            self.assertEqual(panda_tool_from_grasp(legacy, gripper, "tool"), calibration)


if __name__ == "__main__":
    unittest.main()
