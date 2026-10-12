"""Verify learned grasp generation and argument validation."""

import unittest

from controller.agents.models import AgentResponseError
from controller.tools.protocol import ToolError
from tests import test_manipulation_registry as fixtures


class LearnedGraspTests(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.ManipulationRegistryTests()
        self.fixture.setUp()
        self.tools = self.fixture.tools
        self.reference = self.tools.artifacts.store_points(
            [[0, 0, 0]] * 32, frame_id="camera",
            world_from_object=fixtures.translated(1, 2, 3))

    def test_default_and_explicit_learned_use_prediction_service(self):
        for strategy in ({}, {"strategy": "learned"}):
            with self.subTest(strategy=strategy):
                self.fixture.respond("/v1/grasps", {
                    "frame_id": "camera", "grasps": [
                        {"pose": fixtures.translated(0, 0, 0), "confidence": 0.9},
                    ],
                })
                result = self.fixture.execution("grasp", {
                    "points_ref": self.reference, "num_grasps": 8, "top_k": 4, **strategy,
                }).advance(fixtures.obs()).result
                self.assertEqual(result.status, "success")
                path, body = self.fixture.requests[-1]
                self.assertEqual(path, "/v1/grasps")
                self.assertEqual(body["num_grasps"], 8)
                self.assertEqual(body["top_k"], 4)
                self.assertEqual(result.output["grasps"][0]["world_tool_pose"]["position"],
                                 [1.0, 2.0, 2.9])

    def test_unknown_strategy_rejected_by_registry_and_direct_calls(self):
        for strategy in ("unknown", "body_center", "parallel_jaw"):
            args = {"points_ref": self.reference, "strategy": strategy}
            with self.subTest(strategy=strategy):
                with self.assertRaises(AgentResponseError):
                    self.fixture.execution("grasp", args)
                with self.assertRaisesRegex(ToolError, "Unknown grasp strategy"):
                    self.tools.grasp(args)
        self.fixture.client.request.assert_not_called()

    def test_direction_arguments_are_disallowed(self):
        for key in ("approach_direction_world", "closing_axis_world", "contact_offset_world"):
            args = {"points_ref": self.reference, key: [0, 0, 1]}
            with self.subTest(key=key):
                with self.assertRaises(AgentResponseError):
                    self.fixture.execution("grasp", args)
                with self.assertRaisesRegex(ToolError, "are not allowed"):
                    self.tools.grasp(args)
        self.fixture.client.request.assert_not_called()


if __name__ == "__main__":
    unittest.main()
