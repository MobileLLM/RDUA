"""Task semantics, variant handle geometry and tolerances for assistant catalogs."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
import unittest
from tempfile import TemporaryDirectory
from math import radians
from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim.core.document_validation import load_validated_document
from codesign.targets import catalog_path, load_task_targets
from codesign.targets.author_assistants import SUITES
from codesign.targets.validate import check_geometry
from codesign.tools import DesignTools
from tests.test_codesign import config, QuietViewer


class AssistantTargetTests(unittest.TestCase):
    def test_selected_objects_goals_and_controls(self):
        for suite in SUITES:
            for cls in TASK_REGISTRY[suite]:
                with self.subTest(task=cls.TASK_ID):
                    path, = (cls.ENV_ROOT / 'task').rglob(cls.TASK_ID + '.yaml')
                    doc = load_validated_document(path, schema_name='task.schema.yaml')
                    catalog = load_task_targets(cls.TASK_ID, suite=suite, workspace_type=doc['workspace_type'])
                    selected = set(getattr(cls, 'OBJECT_IDS', (getattr(cls, 'OBJECT_ID', None),))) - {None}
                    for kind in ('grasp', 'place'):
                        self.assertEqual({t['frame']['entity_id'] for t in catalog['targets'] if t['kind'] == kind}, selected)
                    for t in catalog['targets']:
                        self.assertGreater(t['position_error_tol'], 0)
                        self.assertGreater(t['orientation_error_tol'], 0)
                        if t['kind'] == 'place':
                            self.assertEqual(t['object_state']['region_id'], cls.GOAL_REGION)
                    required = {(e, j) for e, j, _ in getattr(cls, 'CLOSED_JOINTS', ())}
                    if hasattr(cls, 'FIXTURE_ID'):
                        required.add((cls.FIXTURE_ID, cls.JOINT_ID))
                    control = getattr(cls, 'CONTROL', None)
                    if control:
                        required.add(('microwave', 'power_knob') if control == 'microwave' else ('coffee_machine', 'brew_button'))
                    for entity, joint in required:
                        fractions = {s['fraction'] for t in catalog['targets'] if t['kind'] == 'articulation'
                                     for s in t['scene_state'] if (s['entity_id'], s['joint_id']) == (entity, joint)}
                        self.assertEqual(fractions, {0, 1})

    def test_storage_tolerances(self):
        for cls in TASK_REGISTRY['storage_assistant']:
            catalog = load_task_targets(cls.TASK_ID, workspace_type='storage_room', suite='storage_assistant')
            for t in catalog['targets']:
                self.assertAlmostEqual(t['position_error_tol'], .01 if t['kind'] == 'grasp' else .08)
                angle = 15 if t['kind'] == 'grasp' else 60 if t['object_state']['region_id'].startswith('container_') else 20
                self.assertAlmostEqual(t['orientation_error_tol'], radians(angle))

    def test_variant_handles_and_special_goals(self):
        for suite, task in [('pantry_assistant', 'heat_food_bowl_from_fridge_in_microwave'),
                            ('wardrobe_assistant', 'hang_hanger_on_rod'),
                            ('laboratory_assistant', 'put_test_tube_from_incubator_to_rack')]:
            for layout, style in [('layout01', 'style01'), ('layout01', 'style02'), ('layout01', 'style03'), ('layout04', 'style04')]:
                with self.subTest(task=task, layout=layout, style=style), TemporaryDirectory() as temp:
                    args = config(temp, task)
                    args.suite, args.layout, args.style = suite, layout, style
                    owner = DesignTools(args, QuietViewer())
                    try:
                        report = check_geometry(owner)
                        self.assertTrue(report['passed'], report)
                    finally:
                        owner.close()

    def test_catalog_paths_reject_traversal(self):
        for task in ('../missing', '.', '..', ''):
            with self.assertRaises(ValueError):
                catalog_path(task)
        with self.assertRaises(ValueError):
            catalog_path('missing', '../suite')


class ProbeTests(unittest.TestCase):
    def test_force_limited_drawer_contact(self):
        from pathlib import Path
        from codesign.targets.verify import check
        with TemporaryDirectory() as temp:
            args = config(temp, 'pantry_open_top_drawer')
            args.suite = 'pantry_assistant'
            owner = DesignTools(args, QuietViewer())
            try:
                report = check(owner, Path(temp))
                self.assertTrue(report['passed'], report)
                self.assertGreater(report['checks'][0]['contact_steps'], 0)
            finally:
                owner.close()
