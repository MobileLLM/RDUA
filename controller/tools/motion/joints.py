"""Small observation-only tools for debugging absolute-joint environments."""

import numpy as np

from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult, ToolTick


def add_joint_tools(registry, context, initial_logical_actions):
    """Add public joint inspection and short, bounded relative joint commands.

    Retain gripper commands across executions, including when physical joint
    commands omit a gripper. No simulator reference is captured by the tools.
    """
    logical = dict(initial_logical_actions)
    ranges = {
        joint: limits for spec in context["actions"].values()
        for joint, limits in spec["joint_target_ranges"].items()
    }

    def inspect(obs):
        positions = dict(zip(context["joint_ids"], map(float, obs["joint_position"]), strict=True))
        gripper_state = obs.get("manipulation_obs", {}).get("gripper_state", {})
        gripper_motion = {}
        for name, state in gripper_state.items():
            velocities, limits = state.get("joint_velocities", {}), state.get("joint_ranges", {})
            if velocities and all(joint in limits for joint in velocities):
                thresholds = {joint: .1 * (limits[joint][1] - limits[joint][0]) for joint in velocities}
                gripper_motion[name] = {
                    "motion_settled": all(abs(value) <= thresholds[joint] for joint, value in velocities.items()),
                    "velocity_thresholds": thresholds,
                    "note": "Residual motion below 10% of full joint stroke per second; not proof of retention."}
        return ToolResult("success", {
            "joint_positions": positions, "joint_target_ranges": ranges,
            **{
                key: dict(zip(context["joint_ids"], map(float, obs[key]), strict=True))
                for key in ("joint_velocity", "joint_effort") if key in obs
            },
            "gripper_commands": dict(logical),
            "gripper_state": gripper_state, "gripper_motion": gripper_motion,
            "world_tool_pose": obs.get("manipulation_obs", {}).get("world_tool_pose"),
        })

    class Command:
        def __init__(self, args):
            if args.get('ramp_steps', 1) > args['steps']:
                raise ToolError('ramp_steps must not exceed steps')
            self.args = args
            self.action = None
            self.remaining = args["steps"]
            self.start_grippers = dict(logical)

        def advance(self, obs):
            if self.action is None:
                measured = dict(zip(context["joint_ids"], obs["joint_position"], strict=True))
                logical.update(self.args["grippers"])
                self.action = {}
                for robot, spec in context["actions"].items():
                    values = []
                    for i, joint in enumerate(spec["ids"]):
                        if joint in ranges:
                            lower, upper = ranges[joint]
                            target = measured[joint] + self.args["joint_deltas"].get(joint, 0.0)
                            fraction = (np.clip(target, lower, upper) - lower) / (upper - lower)
                            values.append(spec["low"][i] + fraction * (spec["high"][i] - spec["low"][i]))
                        else:
                            values.append(logical[joint])
                    self.action[robot] = np.asarray(values, dtype=spec["dtype"])
            if self.remaining:
                elapsed = self.args['steps'] - self.remaining + 1
                fraction = min(1.0, elapsed / self.args.get('ramp_steps', 1))
                for robot, spec in context['actions'].items():
                    for index, joint in enumerate(spec['ids']):
                        if joint in self.args['grippers']:
                            start = self.start_grippers[joint]
                            self.action[robot][index] = start + fraction * (logical[joint] - start)
                self.remaining -= 1
                return ToolTick(action=self.action)
            return ToolTick(result=ToolResult("success", {
                **inspect(obs).output,
                "note": "Command interval ended. Inspect images; this does not prove target attainment or task success.",
            }))

    registry.register(ToolDefinition(
        "inspect_joints", "Read measured joint positions, physical limits, and last commanded gripper values.",
        {"type": "object", "properties": {}, "additionalProperties": False},
        lambda args, metadata: PerceptionExecution(inspect),
    ))
    registry.register(ToolDefinition(
        "command_joints",
        "Move joints relative to their measured positions by at most 0.15 rad (or metres for linear joints), "
        "holding these absolute targets for 1–10 control steps. Omitted joints hold their start positions. "
        "Grippers: -1 opens, +1 closes; omitted grippers retain their previous command. "
        "Optional ramp_steps gradually changes gripper commands to reduce closing impacts; use at most steps. "
        "Use current_robot_state (or inspect_joints if absent) and inspect images after each command. "
        "When available, gripper_state reports measured finger positions, velocities, and ranges. "
        "A close command is not completed closure. If fingers are still closing, continue physical "
        "closure before lifting; stopped fingers alone do not prove object retention. "
        "gripper_motion.motion_settled distinguishes negligible residual drift from ongoing "
        "closure; when settled, verify retention with the next useful motion instead of more holds. "
        "No collision planning is performed.",
        {
            "type": "object", "additionalProperties": False,
            "required": ["joint_deltas", "grippers", "steps"],
            "properties": {
                "joint_deltas": {"type": "object", "additionalProperties": False, "properties": {
                    joint: {"type": "number", "minimum": -0.15, "maximum": 0.15} for joint in ranges
                }},
                "grippers": {"type": "object", "additionalProperties": False, "properties": {
                    joint: {"type": "number", "minimum": -1.0, "maximum": 1.0} for joint in logical
                }},
                "steps": {"type": "integer", "minimum": 1, "maximum": 10},
                "ramp_steps": {"type": "integer", "minimum": 1, "maximum": 10},
            },
        },
        lambda args, metadata: Command(args),
    ))
    return registry
