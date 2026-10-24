"""World-frame fusion, ambiguity handling, and fresh projection on cache hits."""

import unittest
from copy import deepcopy

import numpy as np

from controller.tools.perception.multiview import fuse_clouds
from tests.support import manipulation as fixtures
from tests.support.manipulation import obs, translated


class FusionGeometryTests(unittest.TestCase):
    def test_rotated_translated_views_recover_same_world_points(self):
        points = np.array(
            [[x * 0.01, y * 0.01, 1.0] for x in range(8) for y in range(8)]
        )
        quarter_turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        translation = np.array([1, 2, 3])
        clouds = [
            {"points": points, "world_from_object": translated(0, 0, 0)},
            {
                "points": (points - translation) @ quarter_turn,
                "world_from_object": {
                    "position": translation.tolist(),
                    "quaternion_wxyz": [2**-0.5, 0, 0, 2**-0.5],
                },
            },
        ]
        fused = fuse_clouds(clouds, 0.003)
        # Floating point roundoff at voxel boundaries can split a bin, but never
        # move a recovered surface away from the independently known geometry.
        distance = np.linalg.norm(fused[:, None] - points[None], axis=-1).min(axis=1)
        self.assertLess(distance.max(), 1e-12)


class MultiviewTests(fixtures.ManipulationTestCase):
    def batch_response(self, response):
        return {
            "results": [
                response
                | {"index": i, "image_index": i, "text_index": 0, "text": "cup"}
                for i in range(2)
            ]
        }

    def views(self):
        observation = obs()
        observation["camera_rgb"]["second"] = observation["camera_rgb"]["front"].copy()
        observation["camera_depth"]["second"] = observation["camera_depth"][
            "front"
        ].copy()
        observation["camera_calibration"] = {
            "front": deepcopy(self.config.camera_calibrations["front"]),
            "second": deepcopy(self.config.camera_calibrations["front"]),
        }
        return observation

    def test_synchronized_fusion_and_exact_rgb_cache(self):
        self.respond("/v1/sam3/batch", self.batch_response(self.sam_response()))
        result = (
            self.execution("multiview", {"cameras": ["front", "second"], "text": "cup"})
            .advance(self.views())
            .result
        )
        self.assertEqual(result.status, "success")
        self.assertEqual(result.output["usable_views"], 2)
        cloud = self.tools.artifacts.get(result.output["points_ref"], "points")
        self.assertEqual(cloud["frame_id"], "world")
        np.testing.assert_allclose(np.asarray(cloud["points"])[:, 2], 3)
        self.assertEqual(len(self.requests), 1)

    def test_cache_reprojects_with_fresh_depth_and_camera_transform(self):
        self.respond("/v1/sam3", self.sam_response())
        observation = self.views()
        args = {"camera": "front", "text": "cup"}
        first = self.tools.sam3(args, observation)
        observation["camera_depth"]["front"] *= 2
        observation["camera_calibration"]["front"]["world_from_camera"] = translated(
            0, 0, 4
        )
        second = self.tools.sam3(args, observation)
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(first.output["objects"][0]["geometry"]["bounds_center"][2], 3)
        self.assertEqual(second.output["objects"][0]["geometry"]["bounds_center"][2], 6)
        observation["camera_rgb"]["front"][0, 0, 0] += 1
        self.respond("/v1/sam3", self.sam_response())
        self.tools.sam3(args, observation)
        self.assertEqual(len(self.requests), 2)

    def test_ambiguity_returns_previews_and_requires_selection(self):
        response = self.sam_response()
        response["objects"] *= 2
        self.respond("/v1/sam3/batch", self.batch_response(response))
        args = {"cameras": ["front", "second"], "text": "cup"}
        result = self.execution("multiview", args).advance(self.views()).result
        self.assertEqual(result.status, "error")
        self.assertNotIn("points_ref", result.output)
        self.assertEqual(len(result.images), 2)
        args["object_indices"] = {"front": 0, "second": 1}
        result = self.execution("multiview", args).advance(self.views()).result
        self.assertEqual(result.status, "success")
        self.assertEqual(len(self.requests), 1)

    def test_rgb_only_view_never_fabricates_cloud(self):
        self.respond("/v1/sam3/batch", self.batch_response(self.sam_response()))
        observation = self.views()
        del observation["camera_depth"]["second"]
        result = (
            self.execution("multiview", {"cameras": ["front", "second"], "text": "cup"})
            .advance(observation)
            .result
        )
        self.assertEqual(result.status, "error")
        self.assertEqual(result.output["usable_views"], 1)
        self.assertNotIn("points_ref", result.output)


if __name__ == "__main__":
    unittest.main()
