"""Synchronized perception batching, association, artifacts, and downstream use."""

import base64
import unittest
from copy import deepcopy
from io import BytesIO
from unittest.mock import patch

import numpy as np
from PIL import Image

from controller.agents.models import AgentResponseError
from controller.tools import ToolError
from controller.tools.manipulation import ArtifactStore, ManipulationTools
from controller.tools.perception.association import associate, compatible
from tests.support import manipulation as fixtures
from tests.support.manipulation import obs, translated


class PerceiveTests(fixtures.ManipulationTestCase):
    def observation(self, cameras):
        source = obs()
        return {
            "observation_step": 17,
            "camera_rgb": {
                c: source["camera_rgb"]["front"].copy() + i
                for i, c in enumerate(cameras)
            },
            "camera_depth": {
                c: source["camera_depth"]["front"].copy() for c in cameras
            },
            "camera_calibration": {
                c: deepcopy(self.config.camera_calibrations["front"]) for c in cameras
            },
        }

    def batch(self, cameras, texts):
        return {
            "results": [
                self.sam_response()
                | {
                    "index": i * len(texts) + t,
                    "image_index": i,
                    "text_index": t,
                    "text": text,
                }
                for i, _ in enumerate(cameras)
                for t, text in enumerate(texts)
            ]
        }

    def test_four_cameras_two_texts_one_request_and_world_clouds(self):
        cameras, texts = ["front", "left", "right", "wrist"], ["cup", "stapler"]
        observation = self.observation(cameras)
        self.respond("/v1/sam3/batch", self.batch(cameras, texts))
        result = (
            self.execution("perceive", {"cameras": cameras, "texts": texts})
            .advance(observation)
            .result
        )
        self.assertEqual(result.status, "success")
        self.assertEqual(len(self.requests), 1)
        path, body = self.requests[0]
        self.assertEqual(path, "/v1/sam3/batch")
        self.assertEqual(body["texts"], texts)
        self.assertNotIn("image", body)
        self.assertEqual(len(body["images"]), 4)
        for camera, encoded in zip(cameras, body["images"]):
            np.testing.assert_array_equal(
                np.asarray(Image.open(BytesIO(base64.b64decode(encoded)))),
                observation["camera_rgb"][camera],
            )
        self.assertEqual(len(result.images), 4)
        self.assertTrue(all(image.pixels.shape[0] > 8 for image in result.images))
        for row in result.output["results"]:
            self.assertEqual(len(row["views"]), 4)
            self.assertEqual(len(row["objects"]), 1)
            obj = row["objects"][0]
            self.assertEqual(obj["association_status"], "matched")
            self.assertEqual(obj["cameras"], cameras)
            cloud = self.tools.artifacts.get(obj["points_ref"], "points")
            self.assertEqual(cloud["frame_id"], "world")
            self.assertEqual(cloud["observation_step"], 17)
            self.assertEqual(obj["point_count"], len(cloud["points"]))
            np.testing.assert_allclose(np.asarray(cloud["points"])[:, 2], 3)
            for view in row["views"]:
                for detection in view["detections"]:
                    self.tools.artifacts.get(detection["mask_ref"], "mask")
                    self.tools.artifacts.get(detection["points_ref"], "points")
        self.respond("/v1/grasps", {"frame_id": "world", "grasps": []})
        self.execution(
            "grasp",
            {
                key: result.output["results"][0]["objects"][0][key]
                for key in ("points_ref", "scene_points_ref")
            },
        ).advance(observation)
        self.assertEqual(self.requests[-1][1]["frame_id"], "world")

    def test_scene_excludes_only_selected_mask_and_fuses_saved_background(self):
        cameras, texts = ["front", "wrist"], ["cube"]
        observation = self.observation(cameras)
        batch = self.batch(cameras, texts)
        for row in batch["results"]:
            objects = []
            for start in (0, 4):
                mask = np.zeros((8, 8), dtype=np.uint8)
                mask[:, start : start + 4] = 255
                buffer = BytesIO()
                Image.fromarray(mask).save(buffer, format="PNG")
                objects.append(
                    {
                        "box": [start, 0, start + 4, 8],
                        "score": 0.9,
                        "mask": base64.b64encode(buffer.getvalue()).decode(),
                    }
                )
            row["objects"] = objects
        self.respond("/v1/sam3/batch", batch)
        result = (
            self.execution(
                "perceive", {"cameras": cameras, "texts": texts, "association": "none"}
            )
            .advance(observation)
            .result
        )
        row = result.output["results"][0]
        first, second = row["views"][0]["detections"]
        scene = self.tools.artifacts.world_points(first["scene_points_ref"])
        other = self.tools.artifacts.world_points(second["points_ref"])
        np.testing.assert_allclose(scene, other)
        self.assertEqual(len(scene), 32)
        fused = (
            self.execution(
                "fuse_detections",
                {
                    "perception_ref": result.output["perception_ref"],
                    "detection_ids": [
                        first["detection_id"],
                        row["views"][1]["detections"][0]["detection_id"],
                    ],
                },
            )
            .advance({})
            .result
        )
        np.testing.assert_allclose(
            self.tools.artifacts.world_points(fused.output["scene_points_ref"]),
            np.concatenate([scene, scene]),
        )
        self.assertEqual(
            self.tools.artifacts.get(fused.output["scene_points_ref"], "points")[
                "observation_step"
            ],
            17,
        )

    def test_full_image_object_has_empty_scene_artifact(self):
        self.respond("/v1/sam3/batch", self.batch(["front"], ["cube"]))
        result = (
            self.execution("perceive", {"cameras": ["front"], "texts": ["cube"]})
            .advance(self.observation(["front"]))
            .result
        )
        obj = result.output["results"][0]["objects"][0]
        self.assertEqual(obj["scene_point_count"], 0)
        self.assertEqual(
            self.tools.artifacts.world_points(obj["scene_points_ref"]).shape, (0, 3)
        )

    def test_cache_reprojects_current_depth_and_moving_camera(self):
        cameras, texts = ["front"], ["cup"]
        observation = self.observation(cameras)
        self.respond("/v1/sam3/batch", self.batch(cameras, texts))
        args = {"cameras": cameras, "texts": texts}
        first = self.execution("perceive", args).advance(observation).result
        observation["camera_depth"]["front"] *= 2
        observation["camera_calibration"]["front"]["world_from_camera"] = translated(
            0, 0, 4
        )
        observation["observation_step"] = 18
        second = self.execution("perceive", args).advance(observation).result
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(
            first.output["results"][0]["objects"][0]["geometry"]["bounds_center"][2], 3
        )
        self.assertEqual(
            second.output["results"][0]["objects"][0]["geometry"]["bounds_center"][2], 6
        )
        self.assertEqual(second.output["observation_step"], 18)

    def test_missing_depth_and_empty_views_are_normal(self):
        cameras, texts = ["front", "wrist"], ["cup", "missing"]
        response = self.batch(cameras, texts)
        for row in response["results"]:
            if row["text"] == "missing":
                row["objects"] = []
        self.respond("/v1/sam3/batch", response)
        observation = self.observation(cameras)
        del observation["camera_depth"]["wrist"]
        result = (
            self.execution("perceive", {"cameras": cameras, "texts": texts})
            .advance(observation)
            .result
        )
        cup, missing = result.output["results"]
        self.assertEqual(len(cup["objects"]), 2)
        self.assertIn("points_ref", cup["objects"][0])
        self.assertIn("points_unavailable", cup["objects"][1])
        self.assertEqual(missing["objects"], [])
        self.assertTrue(all(v["status"] == "no_detection" for v in missing["views"]))

    def test_competing_matches_stay_separate_then_manual_fusion_uses_snapshot(self):
        cameras, texts = ["front", "wrist"], ["cup"]
        response = self.batch(cameras, texts)
        response["results"][0]["objects"] *= 2
        self.respond("/v1/sam3/batch", response)
        result = (
            self.execution("perceive", {"cameras": cameras, "texts": texts})
            .advance(self.observation(cameras))
            .result
        )
        row = result.output["results"][0]
        self.assertEqual(len(row["objects"]), 3)
        self.assertTrue(
            all(o["association_status"] == "ambiguous" for o in row["objects"])
        )
        self.assertEqual(len(row["ambiguities"]), 1)
        args = {
            "perception_ref": result.output["perception_ref"],
            "detection_ids": ["d0_1", "d1_0"],
        }
        fused = self.execution("fuse_detections", args).advance({}).result
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(fused.output["observation_step"], 17)
        self.assertEqual(fused.output["association_status"], "manual")
        np.testing.assert_allclose(fused.output["geometry"]["bounds_center"][2], 3)
        for ids in (["d0_0", "d0_1"], ["d0_0", "foreign"]):
            with self.subTest(ids=ids), self.assertRaises(ToolError):
                self.execution(
                    "fuse_detections", args | {"detection_ids": ids}
                ).advance({})

    def test_none_keeps_views_separate_and_no_cross_prompt_manual_fusion(self):
        cameras, texts = ["front", "wrist"], ["cup", "red cup"]
        self.respond("/v1/sam3/batch", self.batch(cameras, texts))
        result = (
            self.execution(
                "perceive", {"cameras": cameras, "texts": texts, "association": "none"}
            )
            .advance(self.observation(cameras))
            .result
        )
        self.assertEqual([len(r["objects"]) for r in result.output["results"]], [2, 2])
        with self.assertRaises(ToolError):
            self.execution(
                "fuse_detections",
                {
                    "perception_ref": result.output["perception_ref"],
                    "detection_ids": ["d0_0", "d3_0"],
                },
            ).advance({})

    def test_repeated_objects_match_by_geometry_despite_reversed_detection_order(self):
        cameras, texts = ["front", "wrist"], ["cup"]
        observation = self.observation(cameras)
        objects = []
        for start in (0, 12):
            mask = np.zeros((8, 20), dtype=np.uint8)
            mask[:, start : start + 8] = 255
            buffer = BytesIO()
            Image.fromarray(mask).save(buffer, format="PNG")
            objects.append(
                {
                    "score": 0.9,
                    "box": [start, 0, start + 8, 8],
                    "mask": base64.b64encode(buffer.getvalue()).decode(),
                }
            )
        for camera in cameras:
            observation["camera_rgb"][camera] = np.zeros((8, 20, 3), dtype=np.uint8)
            observation["camera_depth"][camera] = np.ones((8, 20))
            observation["camera_calibration"][camera]["resolution"] = [20, 8]
        response = self.batch(cameras, texts)
        for index, row in enumerate(response["results"]):
            row.update(
                width=20, objects=objects if index == 0 else list(reversed(objects))
            )
        self.respond("/v1/sam3/batch", response)
        result = (
            self.execution("perceive", {"cameras": cameras, "texts": texts})
            .advance(observation)
            .result
        )
        row = result.output["results"][0]
        self.assertEqual(
            [o["detection_ids"] for o in row["objects"]],
            [["d0_0", "d1_1"], ["d0_1", "d1_0"]],
        )
        self.assertEqual(row["ambiguities"], [])

    def test_manual_fusion_rejects_missing_and_expired_clouds(self):
        cameras = ["front", "wrist"]
        observation = self.observation(cameras)
        del observation["camera_depth"]["wrist"]
        self.respond("/v1/sam3/batch", self.batch(cameras, ["cup"]))
        result = (
            self.execution("perceive", {"cameras": cameras, "texts": ["cup"]})
            .advance(observation)
            .result
        )
        args = {
            "perception_ref": result.output["perception_ref"],
            "detection_ids": ["d0_0", "d1_0"],
        }
        with self.assertRaisesRegex(ToolError, "no calibrated depth"):
            self.execution("fuse_detections", args).advance({})
        for _ in range(self.tools.artifacts.max_entries):
            self.tools.artifacts.put("mask", {})
        with self.assertRaisesRegex(ToolError, "expired"):
            self.execution("fuse_detections", args).advance({})

    def test_sparse_cloud_preserves_samples_when_voxel_size_is_large(self):
        observation = self.observation(["front"])
        observation["camera_calibration"]["front"]["intrinsics"] = [
            [10000, 0, 4],
            [0, 10000, 4],
            [0, 0, 1],
        ]
        self.respond("/v1/sam3/batch", self.batch(["front"], ["cup"]))
        result = (
            self.execution(
                "perceive", {"cameras": ["front"], "texts": ["cup"], "voxel_size": 0.01}
            )
            .advance(observation)
            .result
        )
        item = result.output["results"][0]["objects"][0]
        self.assertEqual(item["point_count"], 64)

    def test_malformed_mapping_masks_and_missing_camera(self):
        args = {"cameras": ["front"], "texts": ["cup"]}
        for change in (
            {"index": 1},
            {"image_index": 1},
            {"text_index": 1},
            {"index": False},
            {"text": "wrong"},
            {"height": 10},
            {"objects": [{"mask": "bad"}]},
        ):
            response = self.batch(["front"], ["cup"])
            response["results"][0].update(change)
            self.respond("/v1/sam3/batch", response)
            with self.subTest(change=change), self.assertRaises(ToolError):
                self.execution("perceive", args).advance(obs())
        with self.assertRaises(ToolError):
            self.execution("perceive", args).advance({})
        self.assertFalse(self.tools.segmentation_cache)

    def test_argument_and_artifact_capacity_validation(self):
        for args in (
            {"cameras": [], "texts": ["cup"]},
            {"cameras": ["front"] * 2, "texts": ["cup"]},
            {"cameras": ["front"], "texts": []},
            {"cameras": ["front"], "texts": [" "]},
            {"cameras": ["front"], "texts": ["cup"] * 5},
            {"cameras": ["front"], "texts": ["cup"], "image": "invented"},
        ):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("perceive", args)
        self.client.request.assert_not_called()
        self.tools = ManipulationTools(
            self.config, client=self.client, artifacts=ArtifactStore(max_entries=3)
        )
        self.respond("/v1/sam3/batch", self.batch(["front"], ["cup"]))
        with self.assertRaisesRegex(ToolError, "capacity"):
            self.execution(
                "perceive", {"cameras": ["front"], "texts": ["cup"]}
            ).advance(obs())
        self.assertEqual(self.tools.artifacts._counter, 0)


class AssociationTests(unittest.TestCase):
    def detection(self, camera, offset=0):
        points = np.array(
            [[x * 0.01 + offset, y * 0.01, 1.0] for x in range(8) for y in range(8)]
        )
        return {
            "detection_id": camera,
            "camera": camera,
            "world_points": points,
            "mask": np.ones((8, 8), dtype=bool),
            "depth": np.ones((8, 8)),
            "calibration": {
                "intrinsics": [[100, 0, 0], [0, 100, 0], [0, 0, 1]],
                "world_from_camera": translated(0, 0, 0),
                "near_m": 0.01,
                "far_m": 10,
            },
        }

    def test_same_surface_matches_but_separate_objects_and_reprojection_conflicts_do_not(
        self,
    ):
        left, right = self.detection("front"), self.detection("wrist")
        self.assertTrue(compatible(left, right))
        self.assertFalse(compatible(left, self.detection("side", 0.2)))
        right["mask"][:] = False
        self.assertFalse(compatible(left, right))

    def test_partial_overlap_and_rotated_camera(self):
        left, right = self.detection("front"), self.detection("wrist")
        # Partial visible surfaces still share sufficient measured support.
        left["world_points"] = left["world_points"][:48]
        right["world_points"] = right["world_points"][16:]
        self.assertTrue(compatible(left, right))
        # Rotate optical x/y by 180 degrees and translate, preserving projections.
        right["calibration"]["world_from_camera"] = {
            "position": [0.07, 0.07, 0],
            "quaternion_wxyz": [0, 0, 0, 1],
        }
        self.assertTrue(compatible(left, right))

    def test_chain_is_not_merged_without_all_pairwise_support(self):
        detections = [self.detection(c) for c in ["a", "b", "c"]]
        with patch(
            "controller.tools.perception.association.compatible",
            side_effect=lambda a, b: (
                (a["camera"], b["camera"]) in [("a", "b"), ("b", "c")]
            ),
        ):
            groups, ambiguities = associate(detections)
        self.assertEqual(groups, [[0], [1], [2]])
        self.assertEqual(len(ambiguities), 1)


if __name__ == "__main__":
    unittest.main()
