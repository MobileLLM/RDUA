"""Storage target semantics and resolution against all room variants."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')

from tempfile import TemporaryDirectory
import unittest

import numpy as np
from byorobotsim.envs.task.registry import TASK_REGISTRY
from codesign.tools import DesignTools
from codesign.tools.scene import entity_body, matrix, region_pose
from codesign.tools.target_resolution import resolve_target
from tests.test_codesign import QuietViewer, config


class StorageTargetTests(unittest.TestCase):
    def test_all_tasks_and_room_variants(self):
        for cls in TASK_REGISTRY['storage_assistant']:
            for layout in range(1, 5):
                for style in range(1, 5):
                    with self.subTest(task=cls.TASK_ID, layout=layout, style=style), TemporaryDirectory() as temp:
                        args = config(temp, cls.TASK_ID)
                        args.suite = 'storage_assistant'
                        args.layout, args.style = f'layout{layout:02}', f'style{style:02}'
                        tools = DesignTools(args, QuietViewer())
                        try:
                            self.check_catalog(tools, cls)
                        finally:
                            tools.close()

    def check_catalog(self, tools, cls):
        objects = tools.task_document['scenario']['objects']
        expected = {obj['id'] for obj in objects}
        if getattr(cls, 'RESTOCK_RACK', False):
            expected = {obj['id'] for obj in objects
                        if obj['id'].startswith(cls.TARGET_COLOR + '_')
                        and obj['placement']['region'] == f'container_{cls.TARGET_COLOR}_interior'}
        targets = tools.targets['targets']
        self.assertEqual(len(targets), len(expected) * 2)
        original = tools.data.qpos.copy()
        placements = {}
        for target in targets:
            identifier = target['frame']['entity_id']
            self.assertIn(identifier, expected)
            obj = next(obj for obj in objects if obj['id'] == identifier)
            size = np.asarray(obj['box']['size_m'])
            np.testing.assert_allclose(target['collision_bounds_m'], [-size / 2, size / 2])
            data, resolved = resolve_target(tools, target['id'])
            self.assertTrue(np.isfinite(resolved['pose_world']['position_m']).all())
            self.assertEqual(resolved['compatibility'], 'within_nominal_opening')
            if target['kind'] != 'place':
                continue
            recipe = target['object_state']
            goal = recipe['region_id']
            if getattr(cls, 'SWAP_LEVELS', False):
                other, = [other for other in objects if other['id'] != identifier]
                self.assertEqual(goal, other['placement']['region'])
            elif getattr(cls, 'RESTOCK_RACK', False):
                occupied = {other['placement']['region'] for other in objects
                            if other['id'].startswith(cls.TARGET_COLOR + '_')
                            and other['placement']['region'].startswith('rack_')}
                self.assertNotIn(goal, occupied)
                self.assertEqual({goal.rsplit('_', 1)[0]}, {r.rsplit('_', 1)[0] for r in occupied})
            else:
                self.assertEqual(goal, f'container_{identifier.split("_", 1)[0]}_interior')
            p, q = region_pose(tools, data, goal)
            body = entity_body(tools, identifier)
            local = matrix(q).T @ (data.xpos[body] - p)
            np.testing.assert_allclose(local, recipe['position_m'], atol=1e-8)
            self.assertAlmostEqual(local[2] - size[2] / 2, 0)
            self.assertTrue(np.all(np.abs(local[:2]) + size[:2] / 2 <= np.asarray(tools.workspace.regions[goal].size_m) / 2))
            for previous, previous_size in placements.get(goal, []):
                self.assertTrue(np.any(np.abs(local[:2] - previous[:2]) > (size[:2] + previous_size[:2]) / 2))
            placements.setdefault(goal, []).append((local, size))
        np.testing.assert_array_equal(original, tools.data.qpos)
