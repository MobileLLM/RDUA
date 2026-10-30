"""Standalone annotation hands retain the installed Piper material corrections."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

from byorobotsim.sim.core import Workspace
from byorobotsim.sim.core.workspace import InfiniteGround, WorkspaceLayout
from codesign.target_annotation.simulation.hand import load_hand
from codesign.target_annotation.simulation.mujoco.engine import FloatingEngine


CAD_COLOR = '0.792156862745098 0.819607843137255 0.933333333333333 1'


class AnnotationHandMaterialTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.dict('os.environ', {
            'BYOROBOTSIM_EMBODIMENTS_DIR': str(self.root),
        }))
        self.hand = self.root / 'grippers' / 'piper_hand'
        self.hand.mkdir(parents=True)
        self.profile = {
            'open': {'joint7': .035, 'joint8': .035},
            'close': {'joint7': 0., 'joint8': 0.},
            'fingertip': [0., 0., .13],
        }
        (self.hand / 'config.json').write_text(json.dumps(self.profile))

    def write_urdf(self, base_color=CAD_COLOR):
        def visual(color):
            return f'''<visual><geometry><box size=".02 .02 .02"/></geometry>
                <material name=""><color rgba="{color}"/></material></visual>'''

        links = ''.join(
            f'<link name="{name}">{visual(color)}</link>'
            for name, color in (
                ('gripper_base', base_color), ('link7', CAD_COLOR), ('link8', CAD_COLOR),
            )
        )
        joints = ''.join(f'''<joint name="joint{i}" type="prismatic">
            <parent link="gripper_base"/><child link="link{i}"/><axis xyz="0 1 0"/>
            <limit lower="0" upper=".035" effort="10" velocity="1"/></joint>'''
            for i in (7, 8))
        (self.hand / 'gripper.urdf').write_text(f'''<robot name="piper">
            <link name="world"/>{links}
            <joint name="world_joint" type="fixed">
                <parent link="world"/><child link="gripper_base"/></joint>
            {joints}</robot>''')

    def test_corrected_colors_reach_compiled_mujoco_visuals(self):
        self.write_urdf()
        robot, _, profile = load_hand()
        expected = {'gripper_base': (.1, .1, .1, 1.),
                    'link7': (.2, .2, .2, 1.), 'link8': (.2, .2, .2, 1.)}
        engine = FloatingEngine()
        engine.serialize_robot(robot)
        scene = engine.serialize_scene(Workspace(
            'hand_material_test', layout=WorkspaceLayout(InfiniteGround('ground'))))
        model = mujoco.MjModel.from_xml_string(scene.xml)
        for link in robot.links:
            for geometry in link.visuals:
                self.assertEqual(geometry.rgba, expected[link.id])
                np.testing.assert_allclose(
                    model.geom(f'robot/{link.id}/geom/{geometry.id}').rgba, expected[link.id])
        self.assertEqual(profile, self.profile)
        self.assertEqual(robot.gripper_controls['hand'].open_targets, self.profile['open'])

    def test_custom_material_is_preserved(self):
        self.write_urdf(base_color='.8 .1 .2 .6')
        robot, _, _ = load_hand()
        base = next(link for link in robot.links if link.id == 'gripper_base')
        self.assertEqual(base.visuals[0].rgba, (.8, .1, .2, .6))
