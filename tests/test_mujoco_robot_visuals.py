"""MuJoCo material resolution used by the portable robot exporter."""

from types import SimpleNamespace
import unittest

import numpy as np

from controller.tools.manipulation.preparation import visual_rgba


class MaterialTests(unittest.TestCase):
    def test_material_color_and_explicit_geom_override(self):
        model = SimpleNamespace(
            geom_rgba=np.array([[0.5, 0.5, 0.5, 1], [0.2, 0.3, 0.4, 0.8],
                                [0.5, 0.5, 0.5, 1]], dtype=np.float32),
            geom_matid=np.array([0, 0, -1]),
            mat_rgba=np.array([[0.9, 0.92, 0.93, 1]], dtype=np.float32),
        )
        np.testing.assert_array_equal(visual_rgba(model, 0), model.mat_rgba[0])
        np.testing.assert_array_equal(visual_rgba(model, 1), model.geom_rgba[1])
        np.testing.assert_array_equal(visual_rgba(model, 2), model.geom_rgba[2])
