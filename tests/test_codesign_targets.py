"""Target coverage, frame resolution, and isolation across task manifests."""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
from codesign.targets import load_task_targets, target_tolerances, catalog_path
from codesign.tools import DesignTools
from codesign.tools.target_resolution import resolve_target
from tests.test_codesign import QuietViewer, config


class TargetTests(unittest.TestCase):
    def test_all_workstation_tasks_have_json(self):
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        for cls in TASK_REGISTRY['workstation_assistant']:
            catalog = load_task_targets(cls.TASK_ID)
            self.assertTrue(catalog_path(cls.TASK_ID).is_file())
            self.assertEqual(catalog['task'], cls.TASK_ID)
            if cls.TASK_ID != 'hold_pose':
                self.assertTrue(catalog['targets'])
            with TemporaryDirectory() as temp:
                tools = DesignTools(config(temp, cls.TASK_ID), QuietViewer())
                try:
                    original = tools.data.qpos.copy()
                    for target in catalog['targets']:
                        _, resolved = resolve_target(tools, target['id'])
                        self.assertEqual(resolved['position_error_tol'], target['position_error_tol'])
                        self.assertEqual(resolved['orientation_error_tol'], target['orientation_error_tol'])
                        self.assertTrue(np.isfinite(resolved['pose_world']['position_m']).all())
                    np.testing.assert_array_equal(original, tools.data.qpos)
                finally:
                    tools.close()

    def test_unknown_and_independent_loads(self):
        with self.assertRaises(ValueError): load_task_targets('../missing')
        a = load_task_targets('throw_cyan_cube_to_trash')
        a['targets'].clear()
        self.assertEqual(len(load_task_targets('throw_cyan_cube_to_trash')['targets']), 2)

    def test_tolerance_defaults_and_invalid_values(self):
        self.assertEqual(target_tolerances({}), (.005, .05))
        self.assertEqual(target_tolerances(dict(position_error_tol=0, orientation_error_tol=0)), (0, 0))
        for key in ('position_error_tol', 'orientation_error_tol'):
            for value in (-1, float('nan'), float('inf'), None, True, '0.1'):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    target_tolerances({key: value})
