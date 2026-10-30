"""Real simulator transactions and construction prompt examples."""
import json
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from PIL import Image
import yaml
from codesign.tools import DesignTools
from codesign.tools.schemas import TOOLS


class QuietViewer:
    def scene(self, *args): pass
    def camera(self, *args): pass
    def event(self, *args, **kwargs): pass


def config(output, task='throw_cyan_cube_to_trash'):
    return SimpleNamespace(output=Path(output), suite='workstation_assistant', task=task,
        layout='layout01', style='style01', seed=0, image_size=96, max_robots=4, max_modules=120)


ROBOT = """schema_version: '6.0'
grid_unit: 0.01
root_module: base
modules:
- {id: base, type: arm, size_units: [1, 1, 1]}
connections: []
"""


def mount():
    return yaml.safe_dump({'schema_version': '1.0', 'robots': {'robot_a': {'robot': 'hardware', 'mounts': {'primary': {
        'role': 'primary', 'robot_face': 'base:-z', 'region': 'robot_mount_1', 'position_uv_m': [0, 0]}}}}})


class DesignTests(unittest.TestCase):
    def test_prompt_examples_match_robot_and_mount_schemas(self):
        import re
        from codesign.agents.prompts import design_prompt
        from byorobotsim.sim.core.document_validation import load_validated_document
        examples = re.findall(r'```yaml\n(.*?)```', design_prompt(), re.DOTALL)
        self.assertEqual(len(examples), 3)
        with TemporaryDirectory() as temp:
            for index, source in enumerate(examples):
                path = Path(temp) / f'robot_{index}.yaml'
                path.write_text(source)
                load_validated_document(path, schema_name=('robot.mount.schema.yaml' if index == 2
                                                          else 'robot.embodiment.schema.yaml'))


    def test_invalid_schema_versions_return_actionable_feedback(self):
        with TemporaryDirectory() as temp:
            tools = DesignTools(config(temp), QuietViewer())
            try:
                for version in ('1', 'null'):
                    result = tools.submit({'hardware': f'schema_version: {version}\n'}, mount(), {})
                    self.assertFalse(result['valid'])
                    self.assertIn("quoted schema_version: '6.0'", result['error'])
                result = tools.submit({'hardware': ROBOT}, 'schema_version: 1\n', {})
                self.assertFalse(result['valid'])
                self.assertIn("quoted schema_version: '1.0'", result['error'])
                self.assertFalse(tools.finished)
            finally:
                tools.close()




    def test_constructor_self_collision_is_recovered(self):
        from byorobotsim.sim.core import CompositeRobot, RobotSpec
        from byorobotsim.sim.gym.task import _initial_pose

        path = Path(__file__).parent / 'fixtures/codesign/colliding_wrist.yaml'
        spec = RobotSpec.from_yaml(path)
        robot = CompositeRobot.from_spec(spec)
        pose = _initial_pose(robot, spec.initial_pose_rad, {})
        self.assertTrue(robot.check_collisions(pose, calculate_clearance=False).contacts)
        with TemporaryDirectory() as temp:
            t = DesignTools(config(temp), QuietViewer())
            t.targets = {'targets': []}
            try:
                result = t.submit({'hardware': path.read_text()}, mount(), {})
                self.assertTrue(result['valid'], result.get('error'))
                overrides = yaml.safe_load(result['design']['mount_yaml'])['robots']['robot_a']['initial_pose_rad']
                self.assertNotEqual(overrides, dict(spec.initial_pose_rad))
                t.env.reset(seed=0)
                self.assertEqual(t.contacts(t.model, t.data), [])
                t.env.robot.require_collision_free(t.env.initial_pose)
            finally:
                t.close()

    def test_public_tools_and_transaction(self):
        self.assertEqual([t['name'] for t in TOOLS], ['submit', 'finish'])
        with TemporaryDirectory() as temp:
            t = DesignTools(config(temp), QuietViewer())
            try:
                self.assertIsNone(t.env)
                original = t.data.qpos.copy()
                self.assertEqual(len(t.view(0)['images']), 1)
                t.view(dict(look_at_m=[0, 0, .7], distance=2, azimuth=90, elevation=-30))
                np.testing.assert_array_equal(original, t.data.qpos)
                rejected = t.submit({'../bad': ROBOT}, mount(), {})
                self.assertFalse(rejected['valid'])
                self.assertEqual(rejected['design'], dict(robot_yaml={'../bad': ROBOT}, mount_yaml=mount(), assignments={}))
                self.assertEqual(rejected['images'], [])
                self.assertEqual(rejected['camera_names'], [])
                self.assertIsNone(t.env)
                accepted = t.submit({'hardware': ROBOT}, mount(), {})
                self.assertTrue(accepted['valid'], accepted)
                self.assertEqual(accepted['camera_names'], t.camera_names)
                self.assertEqual(len(accepted['images']), t.model.ncam)
                self.assertGreater(t.model.ncam, 0)
                for camera, submitted_image in zip(accepted['camera_names'], accepted['images'], strict=True):
                    viewed_image = t.view(camera)['images'][0]
                    with Image.open(t.output / submitted_image) as submitted, Image.open(t.output / viewed_image) as viewed:
                        # Separate GL contexts can differ by one colour level at antialiased edges.
                        np.testing.assert_allclose(np.asarray(submitted), np.asarray(viewed), rtol=0, atol=1)
                self.assertEqual(accepted['robot_ids'], ['robot_a'])
                previous = t.env
                with patch('codesign.tools.spatial.SpatialTools.render', side_effect=RuntimeError('render failed')):
                    failed_preview = t.submit({'hardware': ROBOT}, mount(), {})
                self.assertFalse(failed_preview['valid'])
                self.assertIn('render failed', failed_preview['error'])
                self.assertEqual(failed_preview['images'], [])
                self.assertIs(t.env, previous)
                self.assertEqual(t.loaded_revision, accepted['revision'])
                with patch.object(t, 'contacts', return_value=[{'bodies': ['robot/base', 'desk']} ]):
                    collision = t.submit({'hardware': ROBOT}, mount(), {})
                self.assertFalse(collision['valid'])
                self.assertIn('Initial robot collisions', collision['error'])
                self.assertEqual(collision['design'], accepted['design'])
                self.assertEqual(collision['camera_names'], accepted['camera_names'])
                self.assertEqual(len(collision['images']), t.model.ncam)
                self.assertGreater(collision['attempted_revision'], collision['revision'])
                for path in collision['images']:
                    with Image.open(t.output / path) as preview:
                        preview.verify()
                saved = t.output / f"revision_{collision['attempted_revision']:03d}" / 'submission_result.json'
                self.assertEqual(json.loads(saved.read_text()), collision)
                with patch.object(t, 'contacts', return_value=[{'bodies': ['robot/base', 'desk']}]), patch(
                    'codesign.tools.spatial.SpatialTools.render', side_effect=RuntimeError('preview unavailable')
                ):
                    failed_collision_preview = t.submit({'hardware': ROBOT}, mount(), {})
                self.assertIn('Initial robot collisions', failed_collision_preview['error'])
                self.assertIn('preview unavailable', failed_collision_preview['preview_error'])
                self.assertEqual(failed_collision_preview['images'], [])
                self.assertEqual(failed_collision_preview['design'], accepted['design'])
                self.assertIs(t.env, previous)
                self.assertEqual(t.loaded_revision, accepted['revision'])
                self.assertFalse(t.submit({}, '', {})['valid'])
                self.assertIs(t.env, previous)
                assignments = {target['id']: 'robot_a' for target in t.targets['targets']}
                with patch.object(t.reachability, 'validate_reachability') as solve:
                    result = t.submit({'hardware': ROBOT}, mount(), {})
                    self.assertEqual(result['status'], 'invalid_assignment')
                    solve.assert_not_called()
                result = t.submit({'hardware': ROBOT}, mount(), assignments)
                self.assertFalse(result['satisfied'])
                self.assertTrue(all(r['status'] == 'error' for r in result['targets']))
            finally:
                t.close()


    def test_initial_pose_recovery_is_saved_and_survives_reset(self):
        with TemporaryDirectory() as temp:
            t = DesignTools(config(temp), QuietViewer())
            source = yaml.safe_load(Path('codesign/examples/3_dof/robot.yaml').read_text())
            source.pop('initial_pose_rad')
            source.pop('$schema', None)
            real_contacts = t.contacts
            calls = 0

            def initially_blocked(model, data):
                nonlocal calls
                calls += 1
                if calls == 1:
                    return [dict(bodies=['robot/base', 'workspace/test'], penetration_m=.1)]
                return real_contacts(model, data)

            try:
                with patch.object(t, 'contacts', side_effect=initially_blocked):
                    result = t.submit({'hardware': yaml.safe_dump(source)}, mount(), {})
                self.assertTrue(result['valid'], result.get('error'))
                saved = yaml.safe_load(result['design']['robot_yaml']['hardware'])
                self.assertTrue(saved['initial_pose_rad'])
                path = t.output / 'revision_001' / 'hardware.yaml'
                self.assertEqual(yaml.safe_load(path.read_text()), saved)
                before = t.data.qpos.copy()
                t.env.reset(seed=0)
                np.testing.assert_allclose(t.data.qpos, before)
                self.assertEqual(real_contacts(t.model, t.data), [])
            finally:
                t.close()

    def test_finish_requires_current_successful_validation(self):
        with TemporaryDirectory() as temp:
            t = DesignTools(config(temp), QuietViewer())
            # Isolate completion state from IK using an empty target set.
            t.targets = {'targets': []}
            try:
                self.assertFalse(t.finish()['finished'])
                self.assertTrue(t.submit({'hardware': ROBOT}, mount(), {})['valid'])
                self.assertEqual(t.module_count, 1)
                self.assertTrue(t.validation_result['satisfied'])
                self.assertTrue(t.submit({'hardware': ROBOT}, mount(), {})['satisfied'])
                self.assertFalse(t.finished)
                self.assertFalse((t.output / 'result.json').exists())
                # A rejected candidate preserves the validated current design.
                self.assertFalse(t.submit({}, '', {})['valid'])
                self.assertTrue(t.finish()['finished'])
                self.assertTrue((t.output / 'result.json').exists())
                # An accepted candidate runs validation immediately.
                self.assertTrue(t.submit({'hardware': ROBOT}, mount(), {})['valid'])
                self.assertFalse(t.finished)
                self.assertTrue(t.validation_result['satisfied'])
                self.assertFalse((t.output / 'result.json').exists())
                self.assertTrue(t.submit({'hardware': ROBOT}, mount(), {})['satisfied'])
                self.assertFalse(t.submit({'hardware': ROBOT}, mount(), {'unknown': 'robot_a'})['satisfied'])
                self.assertFalse(t.finish()['finished'])
            finally:
                t.close()


