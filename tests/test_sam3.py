"""Segmentation requests, depth projection, caching and mask validation."""

import base64
import json
import unittest
from copy import deepcopy
from io import BytesIO

import numpy as np
from PIL import Image

from controller.agents.models import AgentResponseError
from controller.tools import ToolError
from controller.tools.geometry import masked_points
from controller.tools.manipulation import ArtifactStore, ManipulationTools
from tests.support.manipulation import IDENTITY, ManipulationTestCase, obs, translated


class SAM3Tests(ManipulationTestCase):
    def test_depth_projection_excludes_background_at_mask_boundary(self):
        mask = np.zeros((12, 12), dtype=bool)
        mask[2:10, 2:10] = True
        depth = np.full((12, 12), 3.0)
        depth[3:9, 3:9] = 1.0
        calibration = {
            "resolution": [12, 12],
            "intrinsics": [[100, 0, 6], [0, 100, 6], [0, 0, 1]],
            "world_from_camera": IDENTITY,
            "near_m": 0.01,
            "far_m": 10,
        }
        points, _ = masked_points(depth, mask, calibration)
        self.assertEqual(len(points), 36)
        np.testing.assert_allclose(points[:, 2], 1)
        thin = np.zeros_like(mask)
        thin[2:10, 4:8] = True
        points, _ = masked_points(np.ones_like(depth), thin, calibration)
        self.assertEqual(len(points), 32)

    def test_sam3_encodes_current_rgb_and_keeps_masks_out_of_actor_history(self):
        self.respond("/v1/sam3", self.sam_response())
        result = (
            self.execution("sam3", {"camera": "front", "text": "cup"})
            .advance(obs())
            .result
        )
        payload = self.requests[0][1]
        with Image.open(BytesIO(base64.b64decode(payload["image"]))) as image:
            np.testing.assert_array_equal(np.array(image), obs()["camera_rgb"]["front"])
        self.assertEqual(payload["text"], "cup")
        self.assertEqual(result.status, "success")
        item = result.output["objects"][0]
        self.assertNotIn("mask", item)
        self.assertEqual(
            self.tools.artifacts.get(item["mask_ref"], "mask")["mask"].shape, (8, 8)
        )
        cloud = self.tools.artifacts.get(item["points_ref"], "points")
        self.assertEqual(len(cloud["points"]), 64)
        np.testing.assert_allclose(cloud["points"][0], [-0.04, -0.04, 1])
        self.assertEqual(cloud["world_from_object"], translated(0, 0, 2))
        self.assertLess(len(json.dumps(result.output)), 1000)
        self.assertEqual(len(result.images), 1)
        self.assertIn('SAM3 "cup"', result.images[0].caption)
        self.assertFalse(
            np.array_equal(result.images[0].pixels, obs()["camera_rgb"]["front"])
        )
        self.assertFalse(result.images[0].pixels.flags.writeable)

    def test_sam3_batch_returns_separate_refs_previews_and_clouds(self):
        self.respond(
            "/v1/sam3/batch",
            {
                "results": [
                    self.sam_response() | {"index": index, "text": text}
                    for index, text in enumerate(["red cube", "green cube"])
                ]
            },
        )
        result = (
            self.execution(
                "sam3", {"camera": "front", "texts": [" red cube ", "green cube"]}
            )
            .advance(obs())
            .result
        )
        self.assertEqual(len(self.requests), 1)
        body = self.requests[0][1]
        self.assertEqual(body["texts"], ["red cube", "green cube"])
        with Image.open(BytesIO(base64.b64decode(body["image"]))) as image:
            np.testing.assert_array_equal(np.array(image), obs()["camera_rgb"]["front"])
        rows = result.output["results"]
        self.assertEqual([r["text"] for r in rows], ["red cube", "green cube"])
        self.assertEqual([r["index"] for r in rows], [0, 1])
        self.assertEqual(len(result.images), 2)
        self.assertEqual(
            [c["label"] for c in result.scene["clouds"]],
            ["red cube #0", "green cube #0"],
        )
        refs = [r["objects"][0]["points_ref"] for r in rows]
        self.assertNotEqual(*refs)
        for reference in refs:
            self.assertEqual(
                len(self.tools.artifacts.get(reference, "points")["points"]), 64
            )
        self.assertNotIn('"mask":', json.dumps(result.output))

    def test_sam3_batch_empty_prompt_and_missing_depth_are_normal(self):
        self.respond(
            "/v1/sam3/batch",
            {
                "results": [
                    self.sam_response() | {"index": 0, "text": "cup", "objects": []},
                    self.sam_response() | {"index": 1, "text": "table"},
                ]
            },
        )
        observation = obs()
        del observation["camera_depth"]
        result = (
            self.execution("sam3", {"camera": "front", "texts": ["cup", "table"]})
            .advance(observation)
            .result
        )
        self.assertEqual(result.status, "success")
        self.assertEqual(result.output["results"][0]["objects"], [])
        self.assertIn("points_unavailable", result.output["results"][1]["objects"][0])
        self.assertEqual(result.scene["clouds"], [])

    def test_sam3_batch_rejects_malformed_order_and_masks(self):
        for rows in (
            [],
            [self.sam_response() | {"index": 1, "text": "cup"}],
            [self.sam_response() | {"index": 0, "text": "table"}],
            [self.sam_response() | {"index": 0, "text": "cup", "height": 99}],
            [
                self.sam_response()
                | {"index": 0, "text": "cup", "objects": [{"mask": "bad"}]}
            ],
        ):
            with self.subTest(rows=rows):
                self.respond("/v1/sam3/batch", {"results": rows})
                with self.assertRaises(ToolError):
                    self.execution(
                        "sam3", {"camera": "front", "texts": ["cup"]}
                    ).advance(obs())

    def test_sam3_batch_capacity_and_argument_validation(self):
        for args in (
            {"texts": []},
            {"texts": ["cup"] * 5},
            {"text": "cup", "texts": ["cup"]},
        ):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("sam3", {"camera": "front", **args})
        with self.assertRaises(AgentResponseError):
            self.execution("sam3", {"camera": "front", "texts": ["cup", " "]}).advance(
                obs()
            )
        self.tools = ManipulationTools(
            self.config, client=self.client, artifacts=ArtifactStore(max_entries=3)
        )
        with self.assertRaisesRegex(ToolError, "max_objects"):
            self.execution(
                "sam3", {"camera": "front", "texts": ["cup", "table"], "max_objects": 1}
            ).advance(obs())
        self.client.request.assert_not_called()

    def test_sam3_without_depth_still_returns_segmentation(self):
        self.respond("/v1/sam3", self.sam_response())
        observation = obs()
        del observation["camera_depth"]
        result = (
            self.execution("sam3", {"camera": "front", "text": "cup"})
            .advance(observation)
            .result
        )
        for cloud, detected in zip(result.scene["clouds"], result.output["objects"]):
            np.testing.assert_allclose(
                np.mean(cloud["points"], axis=0),
                detected["geometry"]["visible_centroid"],
            )
        self.assertNotIn("clouds", result.output)
        item = result.output["objects"][0]
        self.assertEqual(result.status, "success")
        self.assertNotIn("points_ref", item)
        self.assertIn("camera_depth", item["points_unavailable"])

    def test_sam3_uses_calibration_from_same_observation_for_moving_camera(self):
        self.respond("/v1/sam3", self.sam_response())
        observation = obs()
        calibration = deepcopy(self.config.camera_calibrations["front"])
        calibration["world_from_camera"] = translated(4, 5, 6)
        observation["camera_calibration"] = {"front": calibration}
        result = (
            self.execution("sam3", {"camera": "front", "text": "cup"})
            .advance(observation)
            .result
        )
        for cloud, detected in zip(result.scene["clouds"], result.output["objects"]):
            np.testing.assert_allclose(
                np.mean(cloud["points"], axis=0),
                detected["geometry"]["visible_centroid"],
            )
        self.assertNotIn("clouds", result.output)
        cloud = self.tools.artifacts.get(
            result.output["objects"][0]["points_ref"], "points"
        )
        self.assertEqual(cloud["world_from_object"], translated(4, 5, 6))

    def test_projection_filters_invalid_and_far_plane_depth(self):
        depth = np.ones((8, 8))
        depth[0] = np.nan
        depth[1] = 10
        depth[2] = 0
        points, _ = masked_points(
            depth, np.ones((8, 8), dtype=bool), self.config.camera_calibrations["front"]
        )
        self.assertEqual(len(points), 40)
        depth[3:5] = -1
        with self.assertRaisesRegex(ToolError, "32"):
            masked_points(
                depth,
                np.ones((8, 8), dtype=bool),
                self.config.camera_calibrations["front"],
            )

    def test_sam3_rejects_malformed_masks_and_insufficient_artifact_capacity(self):
        response = self.sam_response()
        response["objects"][0]["mask"] = "not base64"
        self.respond("/v1/sam3", response)
        with self.assertRaisesRegex(ToolError, "Malformed SAM3"):
            self.execution("sam3", {"camera": "front", "text": "cup"}).advance(obs())
        self.tools = ManipulationTools(
            self.config, client=self.client, artifacts=ArtifactStore(max_entries=1)
        )
        with self.assertRaisesRegex(ToolError, "max_objects"):
            self.execution(
                "sam3", {"camera": "front", "text": "cup", "max_objects": 1}
            ).advance(obs())
        self.assertEqual(len(self.requests), 1)


if __name__ == "__main__":
    unittest.main()
