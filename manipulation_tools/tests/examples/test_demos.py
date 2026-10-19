"""Demo export, orchestration, and optional viewer regressions."""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

from manipulation_tools.client import Result


EXAMPLES = Path(__file__).resolve().parents[2]/'examples'
AVAILABLE = all(importlib.util.find_spec(name) for name in ('numpy', 'scipy', 'yaml', 'trimesh'))
VISUALIZATION = all(importlib.util.find_spec(name) for name in ('viser', 'yourdfpy'))
URDF = '''<robot name="armbot_test">
    <link name="base"><visual><geometry><sphere radius="0.02"/></geometry>
        <material name="white"><color rgba="0.92 0.93 0.94 1"/></material></visual></link>
    <link name="arm"/><link name="hand__tool0"/><link name="finger"/>
    <joint name="yaw" type="revolute"><parent link="base"/><child link="arm"/>
        <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
        <limit lower="-3" upper="3" effort="1" velocity="2"/></joint>
    <joint name="mount" type="fixed"><parent link="arm"/><child link="hand__tool0"/>
        <origin xyz="0.2 0 0"/></joint>
    <joint name="jaw" type="prismatic"><parent link="hand__tool0"/><child link="finger"/>
        <axis xyz="0 1 0"/><limit lower="0" upper="0.05" effort="1" velocity="1"/></joint>
</robot>'''


class DemoClient:
    def __init__(self):
        self.calls = []

    def result(self, method, payload, data):
        self.calls.append((method, payload))
        return Result('request', {'test': '1'}, data)

    def register_file(self, config):
        return self.result('register', {'config': str(config)}, {'kinematics_id': 'armbot'})

    def wait_ready(self, identity):
        return self.result('ready', {'identity': identity}, {'status': 'ready'})

    def scene(self, **payload):
        return self.result('scene', payload, {'scene_id': 'empty', 'obstacles': payload['obstacles']})

    def ik(self, **payload):
        return self.result('ik', payload, {'solutions': [{'success': True,
            'joints': payload['current_joints'], 'collision_status': 'clear'}]})

    def trajectory(self, **payload):
        return self.result('trajectory', payload, {'success': True, 'action_chunk': [payload['current_joints']],
            'total_steps': 1, 'truncated': False, 'control_frequency': payload['control_frequency'],
            'max_joint_angle_target_change': payload['max_joint_angle_target_change']})

    def grasps(self, **payload):
        return self.result('grasps', payload, {'grasps': [{'pose': {}, 'confidence': .5}]})

    def reachable_grasps(self, **payload):
        return self.result('reachable', payload, {'pairs': [], 'generated': 1, 'rejections': {}})


@unittest.skipUnless(AVAILABLE, 'requires NumPy, SciPy, and PyYAML')
class ArmBotDemoTests(unittest.TestCase):
    def setUp(self):
        import yaml
        module_spec = importlib.util.spec_from_file_location('armbot_demo_tests', EXAMPLES/'armbot_demo.py')
        self.demo = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(self.demo)
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.urdf = self.root/'robot.urdf'
        self.urdf.write_text(URDF)
        self.config = self.root/'robot.yaml'
        self.spec = {'asset_root': '.', 'urdf': 'robot.urdf', 'base_link': 'base', 'tool_link': 'hand__tool0',
            'gripper_id': 'gloria_m', 'active_joints': ['yaw'], 'default_joints': {'yaw': 0.},
            'locked_joints': {'jaw': .04}, 'tool_from_grasp': {'position': [.01, 0., 0.],
                'quaternion_wxyz': [1., 0., 0., 0.]}}
        self.config.write_text(yaml.safe_dump(self.spec))
        self.spec, _ = self.demo.load_robot(self.config)

    def test_exported_config_and_known_reachable_world_target(self):
        import numpy as np
        self.assertEqual(self.spec['asset_root'], str(self.root))
        inputs = self.demo.demo_inputs(self.spec, self.urdf)
        np.testing.assert_allclose(inputs['current_pose']['position'], [.2, 0., .2])
        self.assertEqual(inputs['target_joints']['yaw'], .15)
        expected = [.2*np.cos(.15), .2*np.sin(.15), .2]
        np.testing.assert_allclose(inputs['final_pose']['position'], expected)
        self.assertEqual(inputs['world_from_base']['quaternion_wxyz'], [1., 0., 0., 0.])

    def test_export_preserves_visual_colors_mesh_shape_and_collision_geometry(self):
        import numpy as np
        import trimesh
        module_spec = importlib.util.spec_from_file_location('workstation_export_tests', EXAMPLES/'workstation_demo.py')
        exporter = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(exporter)
        vertices = np.array([[0., 0., 0.], [.02, 0., 0.], [0., .03, .04]])
        faces = np.array([[0, 1, 2]])
        visual = SimpleNamespace(id='original_visual', shape='mesh', mesh='original',
            transform=((.01, .02, .03), (1., 0., 0., 0.)), rgba=(.92, .93, .94, 1.))
        collision = SimpleNamespace(id='collision_envelope', shape='box', size=(.01, .02, .03),
            transform=((0., 0., 0.), (1., 0., 0., 0.)))
        robot = SimpleNamespace(meshes={'original': SimpleNamespace(vertices=vertices, faces=faces)},
            links=[SimpleNamespace(id='base', visuals=[visual], collisions=[collision])], joints=[])
        exporter.export_robot(robot, self.root)
        document = ET.parse(self.root/'robot.urdf')
        geometry = document.find('link/visual')
        self.assertEqual(geometry.get('name'), visual.id)
        rgba = [float(value) for value in geometry.find('material/color').get('rgba').split()]
        np.testing.assert_allclose(rgba, visual.rgba)
        np.testing.assert_allclose([float(value) for value in geometry.find('origin').get('xyz').split()], [.01, .02, .03])
        self.assertIsNone(geometry.find('geometry/mesh').get('scale'))
        exported = trimesh.load(self.root/'meshes/original.obj', force='mesh', process=False)
        np.testing.assert_allclose(exported.triangles, vertices[faces], atol=1e-8)
        self.assertIn('\nvn ', (self.root/'meshes/original.obj').read_text())
        self.assertEqual(document.find('link/collision/geometry/box').get('size'), '0.02 0.04 0.06')
        self.assertIsNone(document.find('link/collision/material'))

    def test_demo_never_adds_workspace_obstacles(self):
        client = DemoClient()
        report = self.demo.run_demo(client, self.config, self.spec, self.urdf)
        scenes = [payload for method, payload in client.calls if method == 'scene']
        self.assertEqual(scenes, [{'session_id': 'armbot-empty-demo', 'obstacles': []}])
        self.assertEqual(report['scene']['data']['obstacles'], [])
        trajectory = report['trajectory_input']
        self.assertEqual(trajectory['scene_id'], 'empty')
        self.assertEqual(trajectory['control_frequency'], 10.)
        self.assertEqual(trajectory['chunks'], 16)
        self.assertEqual(trajectory['max_joint_angle_target_change'], 2.)
        self.assertEqual(trajectory['current_pose'], report['demo_inputs']['current_pose'])
        self.assertEqual(len(report['grasp_input']['points']), 2048)
        for method, payload in client.calls:
            if method in ('ik', 'trajectory', 'grasps', 'reachable'):
                self.assertEqual(payload['gripper_id'], 'gloria_m')
        self.assertNotIn('scene_id', [payload for method, payload in client.calls if method == 'ik'][-1])

    def test_skip_grasps_and_custom_trajectory_options(self):
        client = DemoClient()
        report = self.demo.run_demo(client, self.config, self.spec, self.urdf,
            control_frequency=20., chunks=4, max_rate=.5, skip_grasps=True)
        self.assertNotIn('grasp_input', report)
        self.assertNotIn('reachable', report)
        self.assertEqual(report['trajectory_input']['control_frequency'], 20.)
        self.assertEqual(report['trajectory_input']['chunks'], 4)
        self.assertEqual(report['trajectory_input']['max_joint_angle_target_change'], .5)

    @unittest.skipUnless(VISUALIZATION, 'requires the visualization extra')
    def test_empty_scene_viewer_and_report_replay(self):
        sys.path.insert(0, str(EXAMPLES))
        self.addCleanup(sys.path.remove, str(EXAMPLES))
        from armbot_viewer import ArmBotViewer
        inputs = self.demo.demo_inputs(self.spec, self.urdf)
        viewer = ArmBotViewer(self.urdf, self.spec, inputs['world_from_base'], inputs['final_pose'], port=0)
        self.addCleanup(viewer.server.stop)
        self.assertIn('without the workstation', viewer.steps[0].description)
        self.assertFalse(viewer.block.visible)
        import numpy as np
        import viser
        self.assertTrue(all(isinstance(handle, viser.GlbHandle) for handle in viewer.robot._meshes))
        mesh = next(iter(viewer.robot._urdf.scene.geometry.values()))
        np.testing.assert_array_equal(mesh.visual.face_colors[0], [234, 237, 239, 255])
        report = self.demo.run_demo(DemoClient(), self.config, self.spec, self.urdf, viewer=viewer)
        viewer.replay(report)
        self.assertEqual(viewer.obstacle_handles, [])
        self.assertTrue(any('trajectory' in step.label for step in viewer.steps))
        self.assertTrue(any('Reachable grasps' == step.label for step in viewer.steps))
        self.assertEqual(viewer.select.value, viewer.select.options[0])


ROOT = Path(__file__).resolve().parents[3]
FRANKA_VISUALIZATION = all(importlib.util.find_spec(name) for name in ('viser', 'yourdfpy', 'yaml'))


@unittest.skipUnless(FRANKA_VISUALIZATION, 'requires the visualization extra')
class FrankaViewerTests(unittest.TestCase):
    def setUp(self):
        import yaml
        path = ROOT/'manipulation_tools/examples/franka_viewer.py'
        spec = importlib.util.spec_from_file_location('franka_viewer_test_module', path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        self.addCleanup(sys.modules.pop, spec.name, None)
        spec.loader.exec_module(module)
        self.Step = module.Step
        self.spec = yaml.safe_load(path.with_name('franka.yaml').read_text())
        self.base = {'position': [1., .2, .1], 'quaternion_wxyz': [2**-.5, 0., 0., 2**-.5]}
        self.goal = {'position': [1., .6, .5], 'quaternion_wxyz': self.base['quaternion_wxyz']}
        self.viewer = module.FrankaViewer(path.with_name('franka.urdf'), self.spec, self.base, self.goal, port=0)
        self.addCleanup(self.viewer.server.stop)

    def test_blocked_result_and_reset_are_independent(self):
        result = {'solutions': [{'success': False, 'joints': None, 'collision_status': 'no_valid_solution'}]}
        self.viewer.add_ik('Blocked', result, 'Blocked target', blocked=True)
        self.assertTrue(self.viewer.block.visible)
        self.assertIn('starting pose', self.viewer.details.content)
        self.viewer.add_step(self.Step('Reset', 'Scene omitted'))
        self.assertFalse(self.viewer.block.visible)
        self.viewer.move(-1)
        self.assertTrue(self.viewer.block.visible)
        self.assertFalse(self.viewer.follow.value)
        self.viewer.move(-1)
        self.assertFalse(self.viewer.target.visible)
        self.assertTrue(self.viewer.previous.disabled)

    def test_trajectory_targets_and_obstacles_are_stage_specific(self):
        obstacles = [{'name': 'block', 'kind': 'box', 'dimensions': [.1]*3,
            'pose': {'position': [1., .4, .3]}}]
        result = {'success': True, 'action_chunk': [self.spec['default_joints']],
            'control_frequency': 10., 'max_joint_angle_target_change': 2., 'truncated': True}
        self.viewer.add_trajectory('Plan', result, obstacles)
        self.assertEqual(len(self.viewer.obstacle_handles), 1)
        self.assertIn('0.10s', self.viewer.details.content)
        self.viewer.move(-1)
        self.assertEqual(self.viewer.obstacle_handles, [])
        self.viewer.move(1)
        self.assertEqual(len(self.viewer.obstacle_handles), 1)
        self.viewer.follow.value = True
        self.viewer.add_trajectory('Failed', result | {'success': False, 'action_chunk': []}, obstacles)
        self.assertIn('No collision-free trajectory', self.viewer.details.content)

    def test_grasp_selection_uses_returned_world_tool_and_empty_results(self):
        import numpy as np
        pairs = []
        for x in (.8, .9):
            pairs.append({'score': x, 'ik': {'joints': self.spec['default_joints']},
                'world_tool': {'position': [x, .5, .4], 'quaternion_wxyz': [1., 0., 0., 0.]},
                'grasp': {'confidence': .7, 'pose': {'position': [.01, .02, .03], 'quaternion_wxyz': [1., 0., 0., 0.]}}})
        self.viewer.add_reachable({'pairs': pairs, 'generated': 2, 'rejections': {}}, [[0., 0., 0.]], self.goal)
        self.viewer.candidate.value = self.viewer.candidate.options[-1]
        self.viewer.show()
        np.testing.assert_allclose(self.viewer.target.position, [.9, .5, .4])
        np.testing.assert_allclose(self.viewer.grasp.position, [.01, .02, .03])
        np.testing.assert_allclose(self.viewer.object.wxyz, self.goal['quaternion_wxyz'])
        self.assertTrue(self.viewer.grasp.visible)
        self.viewer.add_reachable({'pairs': [], 'generated': 0, 'rejections': {}}, [[0., 0., 0.]], self.goal)
        self.assertFalse(self.viewer.candidate.visible)
        self.assertFalse(self.viewer.grasp.visible)
        self.assertFalse(self.viewer.target.visible)
        self.assertIn('No reachable grasp', self.viewer.details.content)
