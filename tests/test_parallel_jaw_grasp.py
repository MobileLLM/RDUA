"""Check geometric grasp pad placement independently of camera and tool frames."""

from dataclasses import replace
import unittest

import numpy as np

from controller.tools.geometry import compose, rotation
from controller.tools.manipulation import ManipulationTools
from tests import test_manipulation_registry as fixtures


class BoxGraspTests(unittest.TestCase):
    def setUp(self):
        fixture = fixtures.ManipulationRegistryTests()
        fixture.setUp()
        self.fixture = fixture
        config = replace(fixture.config, grasp_contact_center=[0, 0, .12], grasp_max_width=.10)
        self.tools = ManipulationTools(config, client=fixture.client)

    def test_box_grasps_align_registered_contact_center_and_keep_jaws_horizontal(self):
        corners = [[x, y, z] for x in [-.025, .025]
                   for y in [-.025, .025] for z in [-.025, .025]]
        reference = self.tools.artifacts.store_points(corners * 4, frame_id="camera",
                                                      world_from_object=fixtures.translated(1, 2, 3))
        result = self.tools.registry.start("grasp", {"points_ref": reference,
            "strategy": "axis_aligned_box"}, fixtures.context()).advance(fixtures.obs()).result
        self.assertEqual(result.status, "success")
        self.assertEqual(len(result.output["grasps"]), 16)
        self.fixture.client.request.assert_not_called()
        for candidate in result.output["grasps"]:
            world = candidate["world_grasp_pose"]
            matrix = rotation(world["quaternion_wxyz"])
            contact = np.asarray(world["position"]) + matrix @ self.tools.config.grasp_contact_center
            np.testing.assert_allclose(contact, [1, 2, 3])
            self.assertAlmostEqual(matrix[2, 0], 0)
            self.assertLess(matrix[2, 2], -.49)
            recovered = compose(candidate["world_tool_pose"], self.tools.config.tool_from_grasp)
            np.testing.assert_allclose(recovered["position"], world["position"])


if __name__ == "__main__":
    unittest.main()
