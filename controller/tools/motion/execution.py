"""Execute service trajectory chunks using fresh measured state between chunks."""

from copy import deepcopy

import numpy as np

from ..geometry import measured_joints, pose
from ..protocol import ToolError, ToolResult, ToolTick


class TrajectoryExecution:
    def __init__(self, tools, args, context, final_pose):
        self.tools, self.args, self.context = tools, args, context
        self.final_pose = final_pose
        self.pending = []
        self.last_target = None
        self.truncated = False
        self.chunk_count = 0
        self.action_steps = 0
        self.settle_steps = 0
        self.plan = None
        self.plan_ref = None
        self.measured_tool_pose = None
        self.current_joints = None
        self.pose_errors = None
        self.joint_dynamics = {}
        self.settle_errors = []
        self.joint_errors = None
        self.position_tolerance = args.get("position_tolerance", tools.config.tool_position_tolerance)
        self.rotation_tolerance = args.get("rotation_tolerance", tools.config.tool_rotation_tolerance)

    def _new_chunk(self, obs, result=None):
        config = self.tools.config
        if self.chunk_count >= config.max_chunks:
            raise ToolError("Trajectory exceeded max_chunks; inspect observations and replan")
        timestep = float(self.context["control_timestep"])
        if not np.isfinite(timestep) or not 0.001 <= timestep <= 1e6:
            raise ToolError("control_timestep must produce a service-supported frequency")
        current = measured_joints(obs, self.context, config.joint_map)
        self.current_joints = current
        self.measured_tool_pose = obs.get("manipulation_obs", {}).get("world_tool_pose")
        if result is None:
            approach = {}
            if self.args.get("pregrasp_distance", 0) and not self.args.get("cartesian", False):
                from .move_to import resolve_target
                approach["approach_pose"] = resolve_target(self.tools, {**self.args, "pregrasp_distance": 0})
            if self.args.get("continuation"):
                from .move_to import resolve_continuation
                approach["continuation_poses"] = resolve_continuation(self.tools, self.args, self.final_pose)
            result = self.tools.call(
                "trajectory", **self.tools.robot_request(obs, self.context),
                final_pose=self.final_pose, control_frequency=1 / timestep,
                chunks=self.args.get("chunks", config.chunks),
                max_joint_angle_target_change=config.max_joint_angle_target_change * self.args.get('speed_scale', 1.0),
                cartesian=self.args.get("cartesian", False),
                **approach,
            )
        self.plan = deepcopy(result.data)
        self.plan.update(request_id=result.request_id, versions=result.versions)
        self.plan_ref = self.tools.artifacts.put("trajectory", self.plan)
        self.chunk_count += 1
        if self.plan.get("success") is not True:
            detail = self.plan.get("failure_reason")
            if self.args.get("pregrasp_distance", 0):
                detail = ((detail or "Planning failed") +
                    " The contact endpoint must also be feasible; reducing pregrasp distance alone "
                    "cannot fix an unreachable or colliding contact pose. Test a different candidate "
                    "or wrist orientation before repeating the same endpoint.")
            raise ToolError(f"No valid trajectory (artifact {self.plan_ref})" + (f": {detail}" if detail else ""))
        if (self.args.get("execute", True) and "max_steps" in self.args
                and self.plan.get("total_steps", 0) > self.args["max_steps"] - self.action_steps):
            raise ToolError(
                f"Planned motion needs {self.plan['total_steps']} steps before settling, "
                f"exceeding the remaining motion cap {self.args['max_steps'] - self.action_steps}; "
                "choose a shorter path or different grasp, or explicitly revise the motion budget")
        chunk = self.plan.get("action_chunk")
        if not isinstance(chunk, list) or not chunk:
            raise ToolError("Trajectory service returned an empty action chunk")
        if len(chunk) > self.args.get("chunks", config.chunks):
            raise ToolError("Trajectory response exceeds the requested chunk size")
        if type(self.plan.get("truncated")) is not bool:
            raise ToolError("Trajectory response is missing a boolean truncated flag")
        frequency = self.plan.get("control_frequency")
        if not isinstance(frequency, (int, float)) or not np.isclose(frequency, 1 / timestep):
            raise ToolError("Trajectory response frequency differs from the environment")
        limits = {
            joint_id: spec["joint_target_ranges"][joint_id]
            for spec in self.context["actions"].values()
            for joint_id in spec["ids"] if joint_id in spec["joint_target_ranges"]
        }
        previous = current
        for targets in chunk:
            if not isinstance(targets, dict) or set(targets) != set(config.joint_map):
                raise ToolError("Trajectory joint names differ from configured active joints")
            for name, target in targets.items():
                joint_id = config.joint_map[name]
                if joint_id not in limits:
                    raise ToolError(f"Trajectory joint {joint_id} is not a physical action")
                lower, upper = limits[joint_id]
                if type(target) not in (int, float) or not np.isfinite(target) or not lower <= target <= upper:
                    raise ToolError(f"Trajectory target outside physical limits for {joint_id}")
                rate = config.max_joint_angle_target_change * self.args.get('speed_scale', 1.0)
                if abs(target - previous[name]) > rate * timestep + 1e-6:
                    raise ToolError(f"Trajectory target rate exceeded for {joint_id}")
            previous = targets
        self.pending = list(reversed(chunk))
        self.truncated = self.plan["truncated"]

    def _summary(self, **extra):
        grasp_target = {}
        if "grasp_ref" in self.args and "grasp_index" in self.args:
            distance = self.args.get("pregrasp_distance", 0)
            placement = "support_points_ref" in self.args
            grasp_target = {
                "grasp_ref": self.args["grasp_ref"],
                "grasp_index": self.args["grasp_index"],
                "target_kind": "placement" if placement else "pregrasp" if distance else "grasp_contact",
                "pregrasp_distance_m": distance,
            }
            if distance and not placement:
                from .move_to import resolve_target
                contact_args = {"grasp_ref": self.args["grasp_ref"],
                                "grasp_index": self.args["grasp_index"],
                                "pregrasp_distance": 0, "cartesian": True}
                if "offset_world" in self.args:
                    contact_args["offset_world"] = self.args["offset_world"]
                contact_pose = resolve_target(self.tools, contact_args)
                grasp_target.update(
                    contact_pose=contact_pose,
                    contact_approach_executed=False,
                    contact_approach_args=contact_args,
                    next_step=(
                        "Keep the gripper open; execute the contact approach before closing."
                        if extra.get("executed") and extra.get("endpoint_reached") else
                        "Pregrasp has not been reached by this call. Inspect measured state and "
                        "reach a supported pregrasp before executing the contact approach; keep the gripper open."
                    ),
                )
                if self.measured_tool_pose is not None:
                    grasp_target["measured_distance_to_contact_m"] = float(np.linalg.norm(
                        np.asarray(self.measured_tool_pose["position"]) - contact_pose["position"]))
        return {
            "trajectory_ref": self.plan_ref,
            "request_id": self.plan["request_id"], "versions": self.plan["versions"],
            "final_pose": self.final_pose, "truncated": self.truncated,
            "collision_status": self.plan.get("collision_status", "unchecked"),
            "self_collision_check": self.plan.get("self_collision_check"),
            "scene_id": self.plan.get("scene_id"), "scene_revision": self.plan.get("scene_revision"),
            "chunks_planned": self.chunk_count, "action_steps": self.action_steps,
            "total_steps": self.plan.get("total_steps"),
            "duration_seconds": self.plan.get("duration_seconds"), **extra,
            "measured_world_tool_pose": self.measured_tool_pose,
            "measured_joints": self.current_joints,
            "pose_errors": self.pose_errors,
            "joint_errors": self.joint_errors,
            "endpoint_tolerances": {"position_m": self.position_tolerance,
                                    "rotation_rad": self.rotation_tolerance},
            **self.joint_dynamics,
            **grasp_target,
        }

    def advance(self, obs):
        if self.final_pose is None:
            current_pose = obs.get("manipulation_obs", {}).get("world_tool_pose")
            if current_pose is None:
                raise ToolError("from_current requires a measured world_tool_pose")
            from .move_to import resolve_target
            self.final_pose = resolve_target(self.tools, {
                "final_pose": current_pose, "offset_world": self.args["offset_world"],
            })
        self.joint_dynamics = {
            key: dict(zip(self.context["joint_ids"], map(float, obs[key]), strict=True))
            for key in ("joint_velocity", "joint_effort") if key in obs
        }
        self.measured_tool_pose = obs.get("manipulation_obs", {}).get("world_tool_pose")
        if (any(key in self.args for key in ("position_tolerance", "rotation_tolerance"))
                and (self.measured_tool_pose is None or self.position_tolerance is None)):
            raise ToolError("Explicit pose tolerances require measured world_tool_pose and a position tolerance")
        self.current_joints = measured_joints(obs, self.context, self.tools.config.joint_map)
        if not self.pending:
            if self.last_target is not None and not self.truncated:
                measured = measured_joints(obs, self.context, self.tools.config.joint_map)
                errors = {name: abs(measured[name] - target) for name, target in self.last_target.items()}
                self.joint_errors = errors
                reached = all(error <= self.tools.config.joint_tolerance for error in errors.values())
                config = self.tools.config
                if self.position_tolerance is not None and self.measured_tool_pose is not None:
                    actual = pose(self.measured_tool_pose)
                    position_error = float(np.linalg.norm(np.asarray(actual['position']) - self.final_pose['position']))
                    dot = abs(np.dot(actual['quaternion_wxyz'], self.final_pose['quaternion_wxyz']))
                    rotation_error = float(2 * np.arccos(np.clip(dot, 0, 1)))
                    self.pose_errors = {'position_m': position_error, 'rotation_rad': rotation_error}
                    # Redundant arms can settle at the requested tool pose with
                    # a different null-space joint configuration under load.
                    # Accept measured task-space accuracy only once stationary;
                    # retain all joint errors in the result for diagnosis.
                    velocities = self.joint_dynamics.get("joint_velocity", {})
                    stationary = bool(velocities) and max(map(abs, velocities.values())) <= (
                        config.joint_tolerance / self.context["control_timestep"])
                    reached = ((reached or stationary) and position_error <= self.position_tolerance
                               and rotation_error <= self.rotation_tolerance)
                if reached:
                    return ToolTick(result=ToolResult("success", self._summary(
                        executed=True, endpoint_reached=True, joint_errors=errors,
                    )))
                self.settle_errors.append(list(errors.values()))
                stall_window = max(10, int(np.ceil(1.0 / self.context["control_timestep"])))
                self.settle_errors = self.settle_errors[-stall_window:]
                norms = np.linalg.norm(self.settle_errors, axis=1)
                if (len(self.settle_errors) == stall_window
                        and norms[0] - np.min(norms) < config.joint_tolerance * .25):
                    return ToolTick(result=ToolResult("error", self._summary(
                        executed=True, endpoint_reached=False, joint_errors=errors,
                        stalled=True, settle_steps=self.settle_steps,
                    ), "Robot stopped making progress toward the joint/tool targets; inspect contact or change the approach"))
                if self.settle_steps >= self.tools.config.max_settle_steps:
                    return ToolTick(result=ToolResult("error", self._summary(
                        executed=True, endpoint_reached=False, joint_errors=errors,
                    ), "Robot did not reach the final joint/tool targets within max_settle_steps"))
                self.settle_steps += 1
                return self._bounded_action(self.last_target)
            self._new_chunk(obs)
            if not self.args.get("execute", True):
                return ToolTick(result=ToolResult("success", self._summary(
                    executed=False, endpoint_reached=False,
                    chunk_steps=len(self.pending),
                )))
        self.last_target = self.pending.pop()
        return self._bounded_action(self.last_target)

    def _bounded_action(self, targets):
        if self.action_steps >= self.args.get("max_steps", float("inf")):
            return ToolTick(result=ToolResult("error", self._summary(
                executed=True, endpoint_reached=False, motion_budget_exhausted=True,
                settle_steps=self.settle_steps,
            ), "Motion reached max_steps; inspect measured state and revise the path or budget"))
        self.action_steps += 1
        return self._action(targets)

    def _action(self, targets):
        return ToolTick(joint_targets={
            self.tools.config.joint_map[name]: target for name, target in targets.items()
        })
