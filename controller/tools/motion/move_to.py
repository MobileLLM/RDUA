"""Move-to tool arguments, definition, and implementation."""

import numpy as np
from manipulation_tools.client import Result

from ..geometry import compose, pose, rotation
from ..grasping.predict_grasp import grasp_targets

from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import POSE, POSITION, TEXT, arguments
from .execution import TrajectoryExecution


MOVE_TO = arguments({
    "final_pose": POSE,
    "from_current": {"type": "boolean", "const": True},
    "targets": {"type": "array", "items": POSE, "minItems": 1, "maxItems": 64},
    "indices": {"type": "array", "items": {"type": "integer", "minimum": 0},
                "minItems": 1, "maxItems": 64, "uniqueItems": True},
    "grasp_ref": TEXT,
    "grasp_index": {"type": "integer", "minimum": 0},
    "execute": {"type": "boolean", "default": True},
    "cartesian": {"type": "boolean", "default": False},
    "speed_scale": {"type": "number", "minimum": 0.05, "maximum": 1.0, "default": 1.0},
    "chunks": {"type": "integer", "minimum": 1, "maximum": 4096},
    "max_steps": {"type": "integer", "minimum": 1, "maximum": 4096},
    "position_tolerance": {"type": "number", "minimum": 0.001, "maximum": 0.02},
    "rotation_tolerance": {"type": "number", "minimum": 0.01, "maximum": 0.15},
    "offset_world": POSITION,
    "pregrasp_distance": {"type": "number", "minimum": 0, "maximum": 0.3},
    "support_points_ref": TEXT,
    "placement_yaw": {"type": "number", "minimum": -np.pi, "maximum": np.pi},
    "continuation": {"type": "array", "minItems": 1, "maxItems": 8, "items": arguments({
        "offset_world": POSITION, "pregrasp_distance": {"type": "number", "minimum": 0, "maximum": 0.3},
        "support_points_ref": TEXT,
        "placement_yaw": {"type": "number", "minimum": -np.pi, "maximum": np.pi},
    })},
}, allOf=[{
    "if": {"required": ["from_current"]},
    "then": {"not": {"anyOf": [{"required": [key]} for key in (
        "final_pose", "targets", "grasp_ref", "grasp_index", "indices", "pregrasp_distance", "support_points_ref",
    )]}},
}, {
    "if": {"required": ["placement_yaw"]},
    "then": {"required": ["support_points_ref", "grasp_ref"]},
}], oneOf=[
    {"required": ["from_current", "offset_world"]},
    {"required": ["final_pose"], "not": {"anyOf": [
        {"required": [key]} for key in ("grasp_ref", "grasp_index", "indices", "targets",
                                       "pregrasp_distance", "support_points_ref")
    ]}},
    {"required": ["grasp_ref", "grasp_index"], "not": {"anyOf": [
        {"required": [key]} for key in ("final_pose", "targets", "indices")
    ]}},
    {"required": ["targets", "execute"], "properties": {"execute": {"const": False}},
     "not": {"anyOf": [{"required": [key]} for key in ("final_pose", "grasp_ref", "grasp_index", "indices",
                                                       "pregrasp_distance", "support_points_ref")]}},
    {"required": ["grasp_ref", "execute"], "properties": {"execute": {"const": False}},
     "not": {"anyOf": [{"required": [key]} for key in ("final_pose", "targets", "grasp_index")]}},
])


def definition(tools):
    """Bind this tool to an episode manipulation service and artifact store."""
    return ToolDefinition(
        "move_to", "Plan and execute motion to a world-frame final_pose or a grasp_ref/grasp_index. "
        "For a lift, drawer pull, or retreat, from_current=true with offset_world translates the "
        "fresh measured tool pose, preserving orientation; use cartesian=true for straight motion. "
        "This avoids manual pose arithmetic and extra inspection calls. "
        "Batch candidate planning: supply targets or grasp_ref with optional indices and execute=false. "
        "All candidates start from the same measured joints; results follow the selected order. "
        "continuation optionally screens an ordered Cartesian sequence from each candidate endpoint, "
        "without executing the sequence. Each entry specifies offset_world, pregrasp_distance, and/or "
        "support_points_ref relative to the ORIGINAL grasp (an empty entry means contact). For pick/place, "
        "plan the source overhead pose and check continuation=[{}, {offset_world:[0,0,0.04]}, "
        "{support_points_ref:SUPPORT,offset_world:[0,0,0.05]}, {support_points_ref:SUPPORT}]. "
        "This selects an IK branch that can approach, lift, carry and release; independent endpoint "
        "checks do not establish that. Include the same continuation when executing the selected "
        "overhead pose so planning selects a compatible branch. Execute the later motions separately. "
        "Then execute a chosen final_pose or grasp_ref/grasp_index. "
        "max_steps caps the entire motion including settling and replanned chunks; a plan that "
        "already exceeds the cap is rejected before movement. Budget exhaustion reports an error, "
        "never endpoint success. Reserve steps for the rest of the task. "
        "position_tolerance (metres) and rotation_tolerance (radians) explicitly select measured "
        "endpoint accuracy; defaults use configured precision. For free-space clearance or "
        "pregrasp, 0.008m and 0.08rad often suffice; retain tight defaults for contact and release. "
        "execute defaults to true for single targets; false only plans. Uses measured joints, preserves other joints "
        "and gripper commands, and replans truncated chunks from fresh observations. Completion "
        "means final joint targets reached, not that the object-level subgoal is achieved. "
        "offset_world adds a world XYZ translation in metres. With a grasp_ref, pregrasp_distance "
        "retracts along negative grasp approach; joint-space pregrasp plans also check that "
        "the chosen endpoint can continue along a collision-checked Cartesian path to the grasp. "
        "That check does not execute the contact approach: after reaching a pregrasp, keep "
        "the gripper open and call the same grasp_ref/grasp_index with pregrasp_distance=0 "
        "and cartesian=true before closing. "
        "support_points_ref translates the original grasp "
        "to center the grasped object's observed bounds above a support cloud, with its bottom "
        "3mm above the support top; preserves orientation and assumes the object has not slipped. "
        "Optional placement_yaw (radians) rotates the grasp and held object about the source "
        "bounds center around world +Z before placing it. This preserves upright orientation "
        "and may make the destination reachable when the task permits yaw changes. "
        "offset_world is applied afterward in world axes; rotate any source pinch-centering "
        "translation by the same yaw for placement. Screen transport and release before pickup. "
        "Combine support_points_ref with a reachable upward offset_world for transport clearance, then "
        "omit the offset to descend. If the nominal placement is unreachable, screen small 2-5mm "
        "upward offsets to find a close release pose instead of dropping from transport height. "
        "Refresh support perception before placement. "
        "speed_scale in [0.05,1] reduces the configured joint speed for precise approaches. "
        "cartesian=true follows a straight tool path with interpolated orientation; use it for "
        "contact approach, lifting, carrying, placement and retreat. A regular joint path can "
        "rotate the held object between endpoints even when endpoint orientations match. "
        "If a Cartesian carry and one intermediate waypoint fail, try cartesian=false at "
        "low speed with clearance, then verify retention and object orientation.",
        MOVE_TO, lambda args, context: move_to(tools, args, context),
    )


def move_to(tools, args, context):
    if "targets" in args or ("grasp_ref" in args and "grasp_index" not in args):
        if args.get("execute") is not False:
            raise ToolError("Batch trajectory candidates require execute=false")
        return PerceptionExecution(lambda obs: trajectory_batch(tools, args, obs, context))
    return TrajectoryExecution(tools, args, context,
                               None if args.get("from_current") else resolve_target(tools, args))


def resolve_targets(tools, args):
    if "targets" in args:
        return [resolve_target(tools, {"final_pose": target,
            "offset_world": args.get("offset_world", [0, 0, 0])}) for target in args["targets"]]
    candidates = grasp_targets(tools, args["grasp_ref"], args.get("indices"))
    indices = args.get("indices", list(range(len(candidates))))
    return [resolve_target(tools, {**args, "grasp_index": index}) for index in indices]


def trajectory_batch(tools, args, obs, context):
    targets = resolve_targets(tools, args)
    approach = {}
    if args.get("pregrasp_distance", 0) and not args.get("cartesian", False):
        approach["approach_poses"] = resolve_targets(tools, {**args, "pregrasp_distance": 0})
    if args.get("continuation"):
        selected = args.get("indices", list(range(len(targets))))
        approach["continuation_pose_sequences"] = [resolve_continuation(tools,
            {**args, "grasp_index": selected[index]} if "grasp_ref" in args else args, target)
            for index, target in enumerate(targets)]
    timestep = float(context["control_timestep"])
    if not np.isfinite(timestep) or not 0.001 <= timestep <= 1e6:
        raise ToolError("control_timestep must produce a service-supported frequency")
    result = tools.call("trajectory_batch", **tools.robot_request(obs, context), final_poses=targets,
        control_frequency=1 / timestep, chunks=args.get("chunks", tools.config.chunks),
        max_joint_angle_target_change=tools.config.max_joint_angle_target_change * args.get("speed_scale", 1.0),
        cartesian=args.get("cartesian", False), **approach)
    rows = result.data.get("trajectories")
    if not isinstance(rows, list) or len(rows) != len(targets):
        raise ToolError("Trajectory batch must contain one result per target")
    output = []
    for index, (row, target) in enumerate(zip(rows, targets)):
        if not isinstance(row, dict) or row.get("index") != index or type(row.get("success")) is not bool:
            raise ToolError("Malformed trajectory batch result")
        if row["success"]:
            candidate_args = args
            if "grasp_ref" in args:
                selected = args.get("indices", list(range(len(targets))))
                candidate_args = {**args, "grasp_index": selected[index]}
            execution = TrajectoryExecution(tools, candidate_args, context, target)
            execution._new_chunk(obs, Result(result.request_id, result.versions, row))
            summary = execution._summary(executed=False, endpoint_reached=False, chunk_steps=len(execution.pending))
        else:
            summary = {"final_pose": target, "executed": False,
                "trajectory_ref": tools.artifacts.put("trajectory", row),
                "collision_status": row.get("collision_status", "no_valid_solution"),
                "failure_reason": row.get("failure_reason")}
        output.append({**summary, "index": index, "success": row["success"]})
    data = {"trajectories": output, "executed": False, "request_id": result.request_id, "versions": result.versions}
    if "grasp_ref" in args:
        data.update(grasp_ref=args["grasp_ref"], grasp_indices=args.get("indices", list(range(len(targets)))))
    success = any(row["success"] for row in output)
    return ToolResult("success" if success else "error", data, None if success else "No valid trajectories")


def resolve_continuation(tools, args, target):
    """Resolve each check from the original grasp, without accumulating offsets."""
    base = ({"grasp_ref": args["grasp_ref"], "grasp_index": args["grasp_index"]}
            if "grasp_ref" in args else {"final_pose": target})
    if "grasp_ref" not in base and any("support_points_ref" in step or "pregrasp_distance" in step
                                     for step in args["continuation"]):
        raise ToolError("Reference-based continuation checks require a grasp_ref")
    return [resolve_target(tools, {**base, **step}) for step in args["continuation"]]


def resolve_target(tools, args):
    """Resolve a reference-based target for planning and execution."""
    final_pose = (pose(args["final_pose"]) if "final_pose" in args
                  else grasp_targets(tools, args["grasp_ref"], [args["grasp_index"]])[0])
    position = np.asarray(final_pose["position"], dtype=float)
    approach_rotation = np.eye(3)
    if "placement_yaw" in args and "support_points_ref" not in args:
        raise ToolError("placement_yaw requires support_points_ref")
    if "support_points_ref" in args:
        grasp = tools.artifacts.get(args["grasp_ref"], "grasps")
        if not grasp.get("points_ref"):
            raise ToolError("Placement requires a grasp generated from a points_ref")

        def bounds(reference):
            cloud = tools.artifacts.get(reference, "points")
            frame = cloud["world_from_object"]
            points = np.asarray(cloud["points"]) @ rotation(frame["quaternion_wxyz"]).T + frame["position"]
            return np.quantile(points, [0.01, 0.99], axis=0)

        source = bounds(grasp["points_ref"])
        support = bounds(args["support_points_ref"])
        if args.get("placement_yaw", 0):
            yaw = args["placement_yaw"]
            turn = {"position": [0, 0, 0],
                    "quaternion_wxyz": [float(np.cos(yaw / 2)), 0, 0, float(np.sin(yaw / 2))]}
            center = source.mean(axis=0)
            final_pose = compose(turn, {**final_pose, "position": (position - center).tolist()})
            position = np.asarray(final_pose["position"]) + center
            approach_rotation = rotation(turn["quaternion_wxyz"])
        shift = support.mean(axis=0) - source.mean(axis=0)
        shift[2] = support[1, 2] - source[0, 2] + 0.003
        position += shift
    if args.get("pregrasp_distance", 0):
        grasp = tools.artifacts.get(args["grasp_ref"], "grasps")["grasps"][args["grasp_index"]]
        position -= args["pregrasp_distance"] * (approach_rotation @ grasp["approach_direction_world"])
    position += np.asarray(args.get("offset_world", [0, 0, 0]))
    final_pose = pose({**final_pose, "position": position})
    return final_pose
