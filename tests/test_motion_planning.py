"""Trajectory selection, batch validation and pregrasp continuation."""

import unittest

from controller.agents.models import AgentResponseError
from controller.tools import ToolError
from tests.support.manipulation import (
    IDENTITY,
    ManipulationTestCase,
    obs,
    trajectory_response,
    translated,
)


class MotionPlanningTests(ManipulationTestCase):
    def test_trajectory_plan_only_and_grasp_target_selection(self):
        reference = self.tools.artifacts.put(
            "grasps", {"grasps": [{"world_tool_pose": translated(0, 0, 1)}]}
        )
        self.respond("/v1/trajectory", trajectory_response())
        result = (
            self.execution(
                "move_to",
                {
                    "grasp_ref": reference,
                    "grasp_index": 0,
                    "execute": False,
                },
            )
            .advance(obs())
            .result
        )
        self.assertFalse(result.output["executed"])
        self.assertEqual(result.output["action_steps"], 0)
        self.assertEqual(self.requests[0][1]["final_pose"], translated(0, 0, 1))
        artifact = self.tools.artifacts.get(
            result.output["trajectory_ref"], "trajectory"
        )
        self.assertEqual(len(artifact["action_chunk"]), 2)

    def test_trajectory_batch_preserves_selection_and_mixed_failures(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
                ]
            },
        )
        self.respond(
            "/v1/trajectory/batch",
            {
                "trajectories": [
                    trajectory_response(index=0),
                    trajectory_response((), index=1, success=False),
                ]
            },
        )
        tick = self.execution(
            "move_to",
            {
                "grasp_ref": reference,
                "indices": [2, 0],
                "execute": False,
            },
        ).advance(obs())
        self.assertIsNone(tick.joint_targets)
        self.assertEqual(tick.result.status, "success")
        self.assertEqual(tick.result.output["grasp_indices"], [2, 0])
        self.assertEqual(
            tick.result.output["trajectories"][0]["measured_joints"], {"shoulder": 0.0}
        )
        self.assertEqual(
            [r["success"] for r in tick.result.output["trajectories"]], [True, False]
        )
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(
            self.requests[0][1]["final_poses"],
            [translated(2, 0, 0), translated(0, 0, 0)],
        )
        self.assertEqual(self.requests[0][1]["current_joints"], {"shoulder": 0.0})

    def test_pregrasp_checks_continuation_to_original_grasp(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {
                        "world_tool_pose": translated(0, 0, 1),
                        "approach_direction_world": [0, 0, -1],
                    }
                ]
            },
        )
        self.respond("/v1/trajectory", trajectory_response())
        result = (
            self.execution(
                "move_to",
                {
                    "grasp_ref": reference,
                    "grasp_index": 0,
                    "pregrasp_distance": 0.08,
                    "offset_world": [0.1, 0, 0],
                    "execute": False,
                },
            )
            .advance(obs())
            .result
        )
        self.assertEqual(result.status, "success")
        request = self.requests[0][1]
        self.assertEqual(request["final_pose"], translated(0.1, 0, 1.08))
        self.assertEqual(request["approach_pose"], translated(0.1, 0, 1))
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertEqual(result.output["target_kind"], "pregrasp")
        self.assertEqual(result.output["contact_pose"], request["approach_pose"])
        continuation = result.output["contact_approach_args"]
        self.assertNotIn("execute", continuation)
        contact = self.execution("move_to", continuation)
        self.assertEqual(contact.final_pose, request["approach_pose"])
        self.assertTrue(contact.args["cartesian"])

    def test_reached_pregrasp_still_requires_contact_before_closure(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {
                        "world_tool_pose": translated(0, 0, 1),
                        "approach_direction_world": [0, 0, -1],
                    }
                ]
            },
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,)))
        execution = self.execution(
            "move_to",
            {
                "grasp_ref": reference,
                "grasp_index": 0,
                "pregrasp_distance": 0.04,
            },
        )
        execution.advance(obs())
        measured = obs(0.1) | {
            "manipulation_obs": {"world_tool_pose": translated(0, 0, 1.04)}
        }
        result = execution.advance(measured).result
        self.assertEqual(result.status, "success")
        self.assertTrue(result.output["endpoint_reached"])
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertAlmostEqual(result.output["measured_distance_to_contact_m"], 0.04)
        self.assertEqual(result.output["action_steps"], 1)
        self.assertEqual(len(self.requests), 1)

    def test_failed_pregrasp_reports_measured_contact_gap(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {
                        "world_tool_pose": translated(0, 0, 1),
                        "approach_direction_world": [0, 0, -1],
                    }
                ]
            },
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,)))
        execution = self.execution(
            "move_to",
            {
                "grasp_ref": reference,
                "grasp_index": 0,
                "pregrasp_distance": 0.04,
                "max_steps": 1,
            },
        )
        execution.advance(obs())
        measured = obs(0.05) | {
            "manipulation_obs": {"world_tool_pose": translated(0, 0, 1.08)}
        }
        result = execution.advance(measured).result
        self.assertEqual(result.status, "error")
        self.assertFalse(result.output["endpoint_reached"])
        self.assertFalse(result.output["contact_approach_executed"])
        self.assertAlmostEqual(result.output["measured_distance_to_contact_m"], 0.08)

    def test_trajectory_batch_rejects_execution_and_ambiguous_targets(self):
        for args in (
            {"targets": [IDENTITY]},
            {"targets": [IDENTITY], "execute": True},
            {"targets": [], "execute": False},
            {"targets": [IDENTITY], "final_pose": IDENTITY, "execute": False},
            {"grasp_ref": "g", "indices": [0, 0], "execute": False},
        ):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("move_to", args)
        self.client.request.assert_not_called()

    def test_pregrasp_batch_preserves_approach_order(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {
                        "world_tool_pose": translated(index, 0, 0),
                        "approach_direction_world": [0, 0, -1],
                    }
                    for index in range(3)
                ]
            },
        )
        self.respond(
            "/v1/trajectory/batch",
            {
                "trajectories": [
                    trajectory_response(index=0),
                    trajectory_response(index=1),
                ]
            },
        )
        result = (
            self.execution(
                "move_to",
                {
                    "grasp_ref": reference,
                    "indices": [2, 0],
                    "pregrasp_distance": 0.08,
                    "execute": False,
                },
            )
            .advance(obs())
            .result
        )
        request = self.requests[0][1]
        self.assertEqual(
            request["final_poses"], [translated(2, 0, 0.08), translated(0, 0, 0.08)]
        )
        self.assertEqual(
            request["approach_poses"], [translated(2, 0, 0), translated(0, 0, 0)]
        )
        for row, selected in zip(result.output["trajectories"], [2, 0]):
            self.assertEqual(row["target_kind"], "pregrasp")
            self.assertFalse(row["contact_approach_executed"])
            self.assertEqual(row["contact_approach_args"]["grasp_index"], selected)
            self.assertEqual(row["contact_pose"], translated(selected, 0, 0))

    def test_continuation_batch_uses_original_grasp_and_selected_order(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
                ]
            },
        )
        self.respond(
            "/v1/trajectory/batch",
            {
                "trajectories": [
                    trajectory_response(index=0),
                    trajectory_response(index=1),
                ]
            },
        )
        self.execution(
            "move_to",
            {
                "grasp_ref": reference,
                "indices": [2, 0],
                "offset_world": [0, 0, 0.04],
                "continuation": [{}, {"offset_world": [0, 0, 0.03]}],
                "execute": False,
            },
        ).advance(obs())
        request = self.requests[0][1]
        self.assertEqual(
            request["continuation_pose_sequences"],
            [
                [translated(2, 0, 0), translated(2, 0, 0.03)],
                [translated(0, 0, 0), translated(0, 0, 0.03)],
            ],
        )

    def test_single_execution_sends_the_same_continuation(self):
        self.respond("/v1/trajectory", trajectory_response())
        self.execution(
            "move_to",
            {"final_pose": IDENTITY, "continuation": [{"offset_world": [0, 0, 0.05]}]},
        ).advance(obs())
        self.assertEqual(
            self.requests[0][1]["continuation_poses"], [translated(0, 0, 0.05)]
        )

    def test_trajectory_batch_validates_rows_and_path_limits(self):
        for rows in (
            [],
            [trajectory_response(index=1)],
            [trajectory_response(index=0, success="yes")],
            [trajectory_response((3.0,), index=0)],
        ):
            with self.subTest(rows=rows):
                self.respond("/v1/trajectory/batch", {"trajectories": rows})
                with self.assertRaises(ToolError):
                    self.execution(
                        "move_to", {"targets": [IDENTITY], "execute": False}
                    ).advance(obs())
        self.respond(
            "/v1/trajectory/batch",
            {"trajectories": [trajectory_response((), index=0, success=False)]},
        )
        result = (
            self.execution("move_to", {"targets": [IDENTITY], "execute": False})
            .advance(obs())
            .result
        )
        self.assertEqual(result.status, "error")

    def test_move_to_preserves_selected_grasp_indices_and_dynamic_base_pose(self):
        reference = self.tools.artifacts.put(
            "grasps",
            {
                "grasps": [
                    {"world_tool_pose": translated(index, 0, 0)} for index in range(3)
                ]
            },
        )
        self.respond(
            "/v1/trajectory/batch",
            {
                "trajectories": [
                    trajectory_response(index=0),
                    trajectory_response((), index=1, success=False),
                ]
            },
        )
        observation = obs()
        observation["manipulation_obs"] = {"world_from_base": translated(3, 4, 5)}
        result = (
            self.execution(
                "move_to", {"grasp_ref": reference, "indices": [2, 0], "execute": False}
            )
            .advance(observation)
            .result
        )
        self.assertEqual(result.output["grasp_indices"], [2, 0])
        self.assertEqual(
            self.requests[0][1]["final_poses"],
            [translated(2, 0, 0), translated(0, 0, 0)],
        )
        self.assertEqual(self.requests[0][1]["world_from_base"], translated(3, 4, 5))


if __name__ == "__main__":
    unittest.main()
