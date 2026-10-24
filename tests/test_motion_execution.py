"""Measured motion completion, tolerances, chunking and execution budgets."""

import unittest
from dataclasses import replace

import numpy as np

from controller.agents.models import AgentResponseError
from controller.tools import ToolError
from controller.tools.manipulation import ManipulationTools
from tests.support.manipulation import (
    IDENTITY,
    ManipulationTestCase,
    context,
    obs,
    trajectory_response,
    translated,
)


class MotionExecutionTests(ManipulationTestCase):
    def test_motion_budget_rejects_long_plan_before_moving(self):
        tools = ManipulationTools(self.config, client=self.client)
        self.respond("/v1/trajectory", trajectory_response())
        execution = tools.registry.start(
            "move_to", {"final_pose": IDENTITY, "max_steps": 1}, context()
        )
        with self.assertRaisesRegex(ToolError, "exceeding the remaining motion cap"):
            execution.advance(obs())
        self.assertEqual(execution.action_steps, 0)

    def test_motion_budget_includes_settling_without_false_success(self):
        tools = ManipulationTools(self.config, client=self.client)
        self.respond("/v1/trajectory", trajectory_response((0.1,)))
        execution = tools.registry.start(
            "move_to", {"final_pose": IDENTITY, "max_steps": 2}, context()
        )
        self.assertIsNotNone(execution.advance(obs()).joint_targets)
        self.assertIsNotNone(execution.advance(obs(0.05)).joint_targets)
        result = execution.advance(obs(0.05)).result
        self.assertEqual(result.status, "error")
        self.assertTrue(result.output["motion_budget_exhausted"])
        self.assertFalse(result.output["endpoint_reached"])
        self.assertEqual(result.output["action_steps"], 2)

    def test_explicit_clearance_tolerance_does_not_weaken_contact_default(self):
        tools = ManipulationTools(
            replace(self.config, tool_position_tolerance=0.003), client=self.client
        )
        for extra, successful in [({"position_tolerance": 0.008}, True), ({}, False)]:
            self.respond("/v1/trajectory", trajectory_response((0.1,)))
            execution = tools.registry.start(
                "move_to", {"final_pose": IDENTITY, **extra}, context()
            )
            initial = obs()
            initial["manipulation_obs"] = {"world_tool_pose": IDENTITY}
            execution.advance(initial)
            measured = obs(0.1)
            measured["manipulation_obs"] = {"world_tool_pose": translated(0.006, 0, 0)}
            tick = execution.advance(measured)
            self.assertEqual(tick.result is not None, successful)

    def test_explicit_pose_tolerance_requires_measured_pose(self):
        tools = ManipulationTools(self.config, client=self.client)
        execution = tools.registry.start(
            "move_to",
            {
                "final_pose": IDENTITY,
                "position_tolerance": 0.008,
            },
            context(),
        )
        with self.assertRaisesRegex(ToolError, "require measured"):
            execution.advance(obs())

    def test_stalled_endpoint_returns_early_without_weakening_tolerances(self):
        tools = ManipulationTools(
            replace(self.config, max_settle_steps=120), client=self.client
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = tools.registry.start("move_to", {"final_pose": IDENTITY}, context())
        execution.advance(obs())
        for _ in range(10):
            tick = execution.advance(obs(0.05))
        self.assertEqual(tick.result.status, "error")
        self.assertTrue(tick.result.output["stalled"])
        self.assertFalse(tick.result.output["endpoint_reached"])
        self.assertLess(execution.settle_steps, 120)

    def test_relative_trajectory_uses_fresh_pose_once_across_chunks(self):
        self.respond(
            "/v1/trajectory",
            trajectory_response((0.1,), True),
            trajectory_response((0.2,), False),
        )
        execution = self.execution(
            "move_to",
            {
                "from_current": True,
                "offset_world": [0, -0.3, 0.08],
                "cartesian": True,
            },
        )
        first = obs() | {"manipulation_obs": {"world_tool_pose": translated(1, 2, 3)}}
        execution.advance(first)
        second = obs(0.1) | {
            "manipulation_obs": {"world_tool_pose": translated(1, 1.9, 3.02)}
        }
        execution.advance(second)
        for _, request in self.requests:
            np.testing.assert_allclose(
                request["final_pose"]["position"], [1, 1.7, 3.08]
            )
            self.assertEqual(
                request["final_pose"]["quaternion_wxyz"], IDENTITY["quaternion_wxyz"]
            )
            self.assertTrue(request["cartesian"])
        self.assertEqual(len(self.requests), 2)

    def test_relative_trajectory_requires_measurement_and_unambiguous_target(self):
        with self.assertRaises(ToolError):
            self.execution(
                "move_to", {"from_current": True, "offset_world": [0, 0, 0.1]}
            ).advance(obs())
        for args in (
            {"from_current": True},
            {"from_current": True, "offset_world": [0, 0, 0.1], "final_pose": IDENTITY},
            {"from_current": False, "offset_world": [0, 0, 0.1]},
        ):
            with self.subTest(args=args), self.assertRaises(AgentResponseError):
                self.execution("move_to", args)
        self.client.request.assert_not_called()

    def test_trajectory_plans_from_first_observation_and_replans_truncated_chunks(self):
        self.respond(
            "/v1/trajectory",
            trajectory_response(truncated=True),
            trajectory_response((0.3,), False),
        )
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        self.client.request.assert_not_called()
        self.assertEqual(execution.advance(obs()).joint_targets, {"arm/shoulder": 0.1})
        self.assertEqual(
            execution.advance(obs(0.09)).joint_targets, {"arm/shoulder": 0.2}
        )
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(
            execution.advance(obs(0.19)).joint_targets, {"arm/shoulder": 0.3}
        )
        self.assertEqual(self.requests[1][1]["current_joints"], {"shoulder": 0.19})
        self.assertEqual(self.requests[1][1]["control_frequency"], 10)
        result = execution.advance(obs(0.3)).result
        self.assertEqual(result.status, "success")
        self.assertTrue(result.output["endpoint_reached"])
        self.assertEqual(result.output["chunks_planned"], 2)
        self.assertEqual(result.output["action_steps"], 3)

    def test_trajectory_failure_reports_service_reason_before_moving(self):
        self.respond(
            "/v1/trajectory",
            trajectory_response(
                (), success=False, failure_reason="Try a shorter pregrasp distance"
            ),
        )
        with self.assertRaisesRegex(ToolError, "No valid trajectory.*shorter pregrasp"):
            self.execution("move_to", {"final_pose": IDENTITY}).advance(obs())

    def test_trajectory_settling_is_bounded_and_does_not_claim_success(self):
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        for _ in range(3):
            self.assertIsNotNone(execution.advance(obs()).joint_targets)
        result = execution.advance(obs()).result
        self.assertEqual(result.status, "error")
        self.assertFalse(result.output["endpoint_reached"])

    def test_measured_tool_pose_and_joints_must_both_reach_target(self):
        self.tools.config = replace(self.config, tool_position_tolerance=0.003)
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        measured = obs(0.1)
        measured["manipulation_obs"] = {"world_tool_pose": translated(0.02, 0, 0)}
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured = obs(0.08)
        measured["manipulation_obs"] = {"world_tool_pose": translated(0.001, 0, 0)}
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured = obs(0.1)
        measured["manipulation_obs"] = {"world_tool_pose": translated(0.001, 0, 0)}
        result = execution.advance(measured).result
        self.assertEqual(result.status, "success")
        self.assertAlmostEqual(result.output["pose_errors"]["position_m"], 0.001)

    def test_stationary_tool_pose_can_complete_with_nullspace_joint_error(self):
        self.tools.config = replace(self.config, tool_position_tolerance=0.003)
        self.respond("/v1/trajectory", trajectory_response((0.1,), False))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        measured = obs(0.08)
        measured["manipulation_obs"] = {"world_tool_pose": translated(0.001, 0, 0)}
        measured["joint_velocity"] = np.array([0, 0.2])
        self.assertIsNotNone(execution.advance(measured).joint_targets)
        measured["joint_velocity"] = np.zeros(2)
        result = execution.advance(measured).result
        self.assertEqual(result.status, "success")
        self.assertGreater(
            result.output["joint_errors"]["shoulder"], self.config.joint_tolerance
        )

    def test_bad_trajectories_are_rejected_before_any_action(self):
        for response in [
            trajectory_response((), success=False),
            trajectory_response(()),
            trajectory_response((0.1, 3.0)),
            trajectory_response((0.1, 0.9)),
            trajectory_response(control_frequency=20),
            trajectory_response(action_chunk=[{"unexpected": 0.1}]),
        ]:
            with self.subTest(response=response):
                self.respond("/v1/trajectory", response)
                with self.assertRaises(ToolError):
                    self.execution("move_to", {"final_pose": IDENTITY}).advance(obs())

    def test_truncated_trajectory_obeys_max_chunks(self):
        from dataclasses import replace

        self.tools = ManipulationTools(
            replace(self.config, max_chunks=1), client=self.client
        )
        self.respond("/v1/trajectory", trajectory_response((0.1,), True))
        execution = self.execution("move_to", {"final_pose": IDENTITY})
        execution.advance(obs())
        with self.assertRaisesRegex(ToolError, "max_chunks"):
            execution.advance(obs(0.1))
        self.assertEqual(len(self.requests), 1)


if __name__ == "__main__":
    unittest.main()
