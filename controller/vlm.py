"""Stateful planner/actor controller with observation-only tool execution."""

from __future__ import annotations

from collections.abc import Mapping
from copy import deepcopy
from dataclasses import asdict, dataclass, field
from typing import Any
import time

import numpy as np

from .agents.models import (
    AbortDecision, Actor, ActorContext, FinishDecision, Plan, Planner,
    PlannerContext, Subgoal, ToolDecision, parse_decision,
)
from utils.agents.models import AgentResponseError, ImageObservation
from .base import BaseController
from utils.viewer.events import Observer, publish
from .observations import ObservationAdapter
from .tools import ToolError, ToolExecution, ToolRegistry, ToolResult, ToolTick


@dataclass
class ControllerState:
    instruction: str
    subgoals: list[Subgoal] = field(default_factory=list)
    subgoal_index: int = 0
    plan_revision: int = 0
    subgoal_start_images: tuple[ImageObservation, ...] = ()
    tool_history: list[dict[str, Any]] = field(default_factory=list)
    active_tool: ToolExecution | None = None
    episode_history: list[dict[str, Any]] = field(default_factory=list)
    replan_reason: str | None = None
    feedback: str | None = None
    steps: int = 0
    status: str = "running"
    stop_reason: str | None = None
    external_stop_reason: str | None = None


class VLMController(BaseController):
    """Call on_step after each env.step and on_episode_end when the runner stops."""

    def __init__(
        self, context: Mapping[str, Any], *, planner: Planner, actor: Actor,
        tools: ToolRegistry, max_reasoning_steps: int = 16,
        initial_logical_actions: Mapping[str, float] | None = None,
        observer: Observer | None = None,
        joint_feedback_gain: float = 0.0,
        joint_feedback_limit: float = 0.08,
        max_consecutive_motion_failures: int | None = None,
    ) -> None:
        super().__init__(context)
        instruction = self.context.get("description")
        if not isinstance(instruction, str) or not instruction.strip():
            raise ValueError("context.description must contain the language instruction")
        if type(max_reasoning_steps) is not int or max_reasoning_steps < 1:
            raise ValueError("max_reasoning_steps must be a positive integer")
        self.max_steps = self.context.get("max_steps")
        if self.max_steps is not None and (type(self.max_steps) is not int or self.max_steps < 0):
            raise ValueError("max_steps must be a nonnegative integer")
        self.planner = planner
        self.actor = actor
        self.tools = tools
        self.max_reasoning_steps = max_reasoning_steps
        if max_consecutive_motion_failures is not None and (
                type(max_consecutive_motion_failures) is not int or max_consecutive_motion_failures < 1):
            raise ValueError("max_consecutive_motion_failures must be a positive integer or None")
        self._motion_failure_limit = max_consecutive_motion_failures
        self._motion_failures = 0
        self.observations = ObservationAdapter(self.context.get("camera_ids", ()))
        self.state = ControllerState(instruction)
        self.observer = observer
        self._initial_logical_actions = dict(initial_logical_actions or {})
        self._last_action: dict[str, np.ndarray] | None = None
        self._awaiting_step = False
        self._call_count = 0
        self._tool_images: tuple[ImageObservation, ...] = ()
        if not np.isfinite([joint_feedback_gain, joint_feedback_limit]).all() or not 0 <= joint_feedback_gain <= 1 or joint_feedback_limit <= 0:
            raise ValueError("Joint feedback requires gain in [0, 1] and a positive finite limit")
        self._feedback_gain = joint_feedback_gain
        self._feedback_limit = joint_feedback_limit
        self._joint_bias: dict[str, float] = {}
        self._joint_setpoints: dict[str, float] = {}
        self._measured_positions: dict[str, float] = {}
        if self.max_steps == 0:
            self.state.status = "budget_exhausted"
            self.state.stop_reason = "step_limit"

    def _notify(self, event: str, **payload: Any) -> None:
        if self.observer is None:
            return
        state = {
            key: value for key, value in vars(self.state).items()
            if key not in {"active_tool", "subgoal_start_images"}
        }
        state["subgoals"] = [asdict(goal) for goal in self.state.subgoals]
        state["active_tool"] = self.state.active_tool is not None
        state["remaining_steps"] = self.remaining_steps
        publish(self.observer, event, state=state, **payload)

    @property
    def current_subgoal(self) -> Subgoal | None:
        if self.state.subgoal_index < len(self.state.subgoals):
            return self.state.subgoals[self.state.subgoal_index]
        return None

    @property
    def done(self) -> bool:
        return self.state.status != "running"

    @property
    def stop_reason(self) -> str | None:
        return self.state.stop_reason

    @property
    def remaining_steps(self) -> int | None:
        return None if self.max_steps is None else max(0, self.max_steps - self.state.steps)

    def control(self, obs: Mapping[str, Any]) -> dict[str, np.ndarray]:
        if self.done:
            return self._hold(obs)
        if self._awaiting_step:
            raise RuntimeError("Call on_step with the resulting observation before control again")
        hold = self._hold(obs)
        self._measured_positions = dict(zip(self.context["joint_ids"], obs["joint_position"], strict=True))
        images = self.observations.images(obs, self.state.steps)
        self._notify("observation", images=images, scene=self._robot_scene(obs))
        for _ in range(self.max_reasoning_steps):
            if self.done:
                return hold
            try:
                if self.state.active_tool is not None:
                    action = self._advance_tool(obs)
                    if action is not None:
                        return self._emit(action)
                elif not self.state.subgoals:
                    self._plan(images)
                else:
                    self._notify("actor_request")
                    decision = parse_decision(self.actor.decide(ActorContext(
                        instruction=self.state.instruction,
                        start_images=self.state.subgoal_start_images,
                        current_images=images, subgoal=self.current_subgoal,
                        tool_history=tuple(deepcopy(self.state.tool_history)),
                        tools=self.tools.descriptions(), remaining_steps=self.remaining_steps,
                        feedback=self.state.feedback,
                        tool_images=tuple(deepcopy(image) for image in self._tool_images
                                          if image.step == self.state.steps),
                        robot_state={
                            "joint_positions": {name: float(value) for name, value in self._measured_positions.items()},
                            "world_tool_pose": deepcopy(obs.get("manipulation_obs", {}).get("world_tool_pose")),
                            "gripper_state": deepcopy(obs.get("manipulation_obs", {}).get("gripper_state", {})),
                            "gripper_commands": {
                                joint: float(hold[robot][index])
                                for robot, spec in self.context["actions"].items()
                                for index, joint in enumerate(spec["ids"])
                                if joint not in spec["joint_target_ranges"]
                            },
                            "depth_cameras": sorted(set(obs.get("camera_depth", {}))
                                                    & set(obs.get("camera_calibration", {}))),
                        },
                        previous_tool_history=tuple(deepcopy(record)
                            for entry in self.state.episode_history
                            if entry["event"] in {"finish", "replan"}
                            for record in entry.get("tool_history", ())),
                    )))
                    self._notify("actor_decision", decision=asdict(decision))
                    if isinstance(decision, ToolDecision):
                        self._start_tool(decision)
                    elif isinstance(decision, AbortDecision):
                        self._archive("abort", decision.reason)
                        self.state.status = "failed"
                        self.state.stop_reason = decision.reason
                        self._notify("aborted")
                        return hold
                    elif isinstance(decision, FinishDecision):
                        self._archive("finish", decision.reason)
                        self.state.subgoal_index += 1
                        if self.current_subgoal is None:
                            self.state.status = "completed"
                            self.state.stop_reason = decision.reason
                            self._notify("completed")
                            return hold
                        self._enter_subgoal(images)
                    else:
                        self._archive("replan", decision.reason)
                        self.state.subgoals = []
                        self.state.subgoal_index = 0
                        self.state.subgoal_start_images = ()
                        self._tool_images = ()
                        self.state.tool_history = []
                        self.state.replan_reason = decision.reason
                    self.state.feedback = None
                    self._notify("transition")
            except AgentResponseError as exc:
                self.state.feedback = str(exc)
                self._notify("validation_error", error=str(exc))
        return self._emit(hold)

    def _plan(self, images: tuple[ImageObservation, ...]) -> None:
        self._notify("planner_request")
        completed = tuple({
            "subgoal": entry["subgoal"], "reason": entry["reason"],
            "plan_revision": entry["plan_revision"],
        } for entry in self.state.episode_history if entry["event"] == "finish")
        plan = Plan.parse(self.planner.plan(PlannerContext(
            instruction=self.state.instruction, images=images,
            replan_reason=self.state.replan_reason, completed_subgoals=completed,
            feedback=self.state.feedback,
        )))
        self.state.subgoals = plan.subgoals
        self.state.subgoal_index = 0
        self.state.plan_revision += 1
        self.state.episode_history.append({
            "event": "plan", "plan_revision": self.state.plan_revision,
            "step": self.state.steps, "subgoals": asdict(plan)["subgoals"],
        })
        self.state.replan_reason = None
        self.state.feedback = None
        self._enter_subgoal(images)
        self._notify("plan")

    def _enter_subgoal(self, images: tuple[ImageObservation, ...]) -> None:
        self.state.subgoal_start_images = images
        self.state.tool_history = []
        self._tool_images = ()

    def _archive(self, event: str, reason: str) -> None:
        self.state.episode_history.append({
            "event": event, "plan_revision": self.state.plan_revision,
            "step": self.state.steps, "subgoal": asdict(self.current_subgoal),
            "reason": reason, "tool_history": deepcopy(self.state.tool_history),
        })

    def _start_tool(self, decision: ToolDecision) -> None:
        self.tools.validate(decision.tool, decision.args)
        self._tool_started = time.monotonic()
        self._call_count += 1
        self.state.tool_history.append({
            "call_id": self._call_count, "plan_revision": self.state.plan_revision,
            "subgoal_id": self.current_subgoal.id, "tool": decision.tool,
            "args": deepcopy(decision.args), "start_step": self.state.steps,
            "end_step": None, "status": "running", "output": None, "error": None,
        })
        try:
            self._notify("tool_start")
            self.state.active_tool = self.tools.start(decision.tool, decision.args, self.context)
            self._notify("tool_running")
        except ToolError as exc:
            self._complete_tool(ToolResult("error", error=str(exc)))

    def _advance_tool(self, obs: Mapping[str, Any]) -> Mapping[str, np.ndarray] | None:
        try:
            tool_obs = deepcopy(obs)
            # Perception references retain their capture step across subgoals;
            # tools must not confuse cached masks with current object geometry.
            tool_obs["observation_step"] = self.state.steps
            tick = self.state.active_tool.advance(tool_obs)
        except ToolError as exc:
            tick = ToolTick(result=ToolResult("error", error=str(exc)))
        if not isinstance(tick, ToolTick):
            raise TypeError("ToolExecution.advance must return a ToolTick")
        if tick.action is not None:
            return tick.action
        if tick.joint_targets is not None:
            return self._physical_action(tick.joint_targets, obs)
        self._complete_tool(tick.result)
        return None

    def _physical_action(self, targets: Mapping[str, float], obs: Mapping[str, Any]) -> dict[str, np.ndarray]:
        """Overlay physical targets on a hold, preserving other joints and grippers."""
        if not isinstance(targets, Mapping) or not targets:
            raise ValueError("joint_targets must be a nonempty mapping")
        result = self._hold(obs)
        remaining = set(targets)
        for robot_id, spec in self.context["actions"].items():
            for index, joint_id in enumerate(spec["ids"]):
                if joint_id not in targets:
                    continue
                if joint_id not in spec["joint_target_ranges"]:
                    raise ValueError(f"{joint_id} is not a physical joint action")
                lower, upper = spec["joint_target_ranges"][joint_id]
                target = targets[joint_id]
                if not np.isscalar(target) or not np.isfinite(target) or not lower <= target <= upper:
                    raise ValueError(f"Invalid physical target for {joint_id}")
                fraction = (target - lower) / (upper - lower)
                result[robot_id][index] = spec["low"][index] + fraction * (spec["high"][index] - spec["low"][index])
                remaining.discard(joint_id)
        if remaining:
            raise ValueError(f"Unknown physical joint actions: {sorted(remaining)}")
        return result

    def _complete_tool(self, result: ToolResult) -> None:
        if not isinstance(result, ToolResult):
            raise TypeError("Tool completion must provide a ToolResult")
        record = self.state.tool_history[-1]
        previews = tuple(ImageObservation(
            f"Call {record['call_id']} / {record['tool']} / {preview.caption}",
            record["start_step"], preview.pixels,
        ) for preview in result.images)
        self._tool_images = (self._tool_images + previews)[-6:]
        record.update(
            end_step=self.state.steps, status=result.status,
            duration_seconds=time.monotonic() - self._tool_started,
            output=deepcopy(result.output), error=result.error,
            previews=[{"caption": image.camera_id, "step": image.step} for image in previews],
        )
        self.state.active_tool = None
        self._notify("tool_result", previews=previews, scene=result.scene)
        if record["tool"] == "move_to":
            self._motion_failures = self._motion_failures + 1 if result.status == "error" else 0
            if self._motion_failure_limit is not None and self._motion_failures >= self._motion_failure_limit:
                reason = f"Stopped after {self._motion_failures} consecutive failed move_to calls"
                self._archive("abort", reason)
                self.state.status = "failed"
                self.state.stop_reason = reason
                self._notify("aborted")

    def _robot_scene(self, obs):
        joints = dict(zip(self.context["joint_ids"], map(float, obs["joint_position"]), strict=True))
        joints.update(obs.get("viewer_joints", {}))
        return {"joints": joints,
                "world_from_base": obs.get("manipulation_obs", {}).get("world_from_base")}

    def on_step(self, obs: Mapping[str, Any]) -> None:
        """Acknowledge an actual environment step; model/tool calls do not count."""
        if not self._awaiting_step:
            raise RuntimeError("No controller action is awaiting an environment step")
        self._awaiting_step = False
        self.state.steps += 1
        if self.observer is not None:
            self._notify("observation", images=self.observations.images(obs, self.state.steps),
                         scene=self._robot_scene(obs))
        if self.remaining_steps == 0:
            self.on_episode_end("step_limit", obs)

    def on_episode_end(self, reason: str, final_obs: Mapping[str, Any]) -> None:
        """Interrupt pending work without another model request or world action."""
        self._awaiting_step = False
        self.state.external_stop_reason = reason
        if self.done:
            self._notify("episode_end", images=self.observations.images(final_obs, self.state.steps) if self.observer else (),
                         scene=self._robot_scene(final_obs) if self.observer else None)
            return
        if self.state.active_tool is not None:
            self.state.tool_history[-1].update(
                status="interrupted", error=reason, end_step=self.state.steps,
                duration_seconds=time.monotonic() - self._tool_started,
            )
            self.state.active_tool = None
        self.state.status = "budget_exhausted" if reason in {"step_limit", "time_limit", "wall_time_limit"} else "stopped"
        self.state.stop_reason = reason
        self.state.episode_history.append({
            "event": "episode_end", "reason": reason, "step": self.state.steps,
            "tool_history": deepcopy(self.state.tool_history),
        })
        self._notify("episode_end", images=self.observations.images(final_obs, self.state.steps) if self.observer else (),
                         scene=self._robot_scene(final_obs) if self.observer else None)

    def _emit(self, action: Mapping[str, Any]) -> dict[str, np.ndarray]:
        validated = self._validate_action(action)
        self._last_action = deepcopy(validated)
        if self._feedback_gain:
            for robot_id, spec in self.context["actions"].items():
                for index, joint in enumerate(spec["ids"]):
                    if joint not in spec["joint_target_ranges"]:
                        continue
                    lower, upper = spec["joint_target_ranges"][joint]
                    action_low, action_high = spec["low"][index], spec["high"][index]
                    target = lower + (float(validated[robot_id][index]) - action_low) / (action_high - action_low) * (upper - lower)
                    # Integrate the error after the PREVIOUS applied setpoint,
                    # not the next waypoint's change. Clamp to prevent windup
                    # when contact or a stalled joint prevents tracking.
                    error = self._joint_setpoints.get(joint, self._measured_positions[joint]) - self._measured_positions[joint]
                    bias = self._joint_bias.get(joint, 0.0)
                    stationary = abs(target - self._joint_setpoints.get(joint, target)) < 1e-5
                    if stationary and abs(error) <= self._feedback_limit:
                        bias = float(np.clip(bias + self._feedback_gain * error,
                                             -self._feedback_limit, self._feedback_limit))
                    self._joint_bias[joint] = bias
                    self._joint_setpoints[joint] = target
                    command = np.clip(target + bias, lower, upper)
                    validated[robot_id][index] = action_low + (command - lower) / (upper - lower) * (action_high - action_low)
            validated = self._validate_action(validated)
        self._awaiting_step = True
        self._notify("action", action=validated)
        return validated

    def _validate_action(self, action: Mapping[str, Any]) -> dict[str, np.ndarray]:
        specs = self.context["actions"]
        if not isinstance(action, Mapping) or set(action) != set(specs):
            raise ValueError("Action must contain exactly the declared robot IDs")
        validated = {}
        for robot_id, spec in specs.items():
            values = np.asarray(action[robot_id])
            lower, upper = np.asarray(spec["low"]), np.asarray(spec["high"])
            if (
                values.shape != (len(spec["ids"]),) or values.shape != lower.shape
                or values.shape != upper.shape or not np.isfinite(values).all()
                or np.any(values < lower) or np.any(values > upper)
            ):
                raise ValueError(f"Invalid action vector for {robot_id}")
            converted = values.astype(spec["dtype"])
            if not np.isfinite(converted).all() or np.any(converted < lower) or np.any(converted > upper):
                raise ValueError(f"Action cannot be represented in the declared dtype for {robot_id}")
            validated[robot_id] = converted
        return validated

    def _hold(self, obs: Mapping[str, Any]) -> dict[str, np.ndarray]:
        positions = dict(zip(self.context["joint_ids"], obs["joint_position"], strict=True))
        result = {}
        for robot_id, spec in self.context["actions"].items():
            values = []
            for index, joint_id in enumerate(spec["ids"]):
                if joint_id in spec["joint_target_ranges"]:
                    lower, upper = spec["joint_target_ranges"][joint_id]
                    position = self._joint_setpoints.get(joint_id, positions[joint_id]) if self._feedback_gain else positions[joint_id]
                    if not np.isfinite([lower, upper, position]).all() or upper <= lower:
                        raise ValueError(f"Invalid joint position or range for {joint_id}")
                    fraction = (np.clip(position, lower, upper) - lower) / (upper - lower)
                    value = spec["low"][index] + fraction * (spec["high"][index] - spec["low"][index])
                elif self._last_action is not None:
                    value = self._last_action[robot_id][index]
                elif joint_id in self._initial_logical_actions:
                    value = self._initial_logical_actions[joint_id]
                else:
                    raise ValueError(f"Provide initial_logical_actions for {joint_id}")
                values.append(value)
            result[robot_id] = np.asarray(values, dtype=spec["dtype"])
        return self._validate_action(result)
