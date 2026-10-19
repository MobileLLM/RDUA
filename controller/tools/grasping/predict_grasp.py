"""Grasp tool arguments, definition, and implementation."""

import numpy as np

from ..geometry import compose, inverse, pose, rotation
from ..previews import grasp_preview
from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import POSE, POSITION, TEXT, arguments


GRASP = arguments({
    "points_ref": TEXT,
    "scene_points_ref": TEXT,
    "collision_threshold": {"type": "number", "exclusiveMinimum": 0, "maximum": 0.1},
    "points": {"type": "array", "items": POSITION, "minItems": 32, "maxItems": 16384},
    "frame_id": TEXT,
    "world_from_object": POSE,
    "num_grasps": {"type": "integer", "minimum": 1, "maximum": 128},
    "top_k": {"type": "integer", "minimum": 1, "maximum": 64},
}, ("scene_points_ref",), oneOf=[
    {"required": ["points_ref"], "not": {"anyOf": [
        {"required": ["points"]}, {"required": ["world_from_object"]}, {"required": ["frame_id"]},
    ]}},
    {"required": ["points", "frame_id", "world_from_object"], "not": {"required": ["points_ref"]}},
])


def definition(tools):
    """Bind this tool to an episode manipulation service and artifact store."""
    return ToolDefinition(
        "grasp", "Return raw GraspGenX model predictions from a points_ref or measured point cloud in metres. "
        "Preserves model poses, confidences, and order without constraints, refinement, "
        "heuristic ranking. Always filters observed scene collisions and requires scene_points_ref from the "
        "same perceived object; it rejects grasps near observed scene points using the GraspGenX "
        "gripper-mesh filter. collision_threshold is in metres (default 0.02). This tests only "
        "the final gripper pose, not hidden geometry, the arm, or the approach. num_grasps controls sampling; "
        "top_k is the output target after filtering; with a nonempty scene the service filters full batches "
        "and retries up to four batches, skipping duplicate poses. A shortfall is reported in collision_filter. "
        "Adds calibrated world_grasp_pose and world_tool_pose for move_to, plus an "
        "8cm retracted pregrasp pose. Native grasp +Z is approach and +X is jaw closing. "
        "Returns grasp_ref; does not move or close the gripper. Confidence does not "
        "establish reachability, clearance, or retention. Use motion planning to check "
        "the pregrasp and contact path and observations to verify retention. "
        "If candidates are unsuitable, request more samples or refresh the point cloud.",
        GRASP, lambda args, context: PerceptionExecution(lambda obs: grasp(tools, args, obs)),
    )


def grasp(tools, args, obs=None):
    if not tools.config.grasp_enabled:
        raise ToolError("Grasp generation requires calibrated gripper metadata")
    if "points_ref" in args:
        cloud = tools.artifacts.get(args["points_ref"], "points")
    else:
        cloud = {
            "points": args["points"], "frame_id": args["frame_id"],
            "world_from_object": pose(args["world_from_object"]),
        }
    unsupported = set(args) - set(GRASP["properties"])
    if unsupported:
        raise ToolError(f"Unsupported grasp arguments: {', '.join(sorted(unsupported))}")
    filtering = {"filter_collisions": True}
    if "collision_threshold" in args:
        filtering["collision_threshold"] = args["collision_threshold"]
    if "scene_points_ref" not in args:
        raise ToolError("Grasp collision filtering requires scene_points_ref from perception")
    scene = tools.artifacts.world_points(args["scene_points_ref"])
    frame = cloud["world_from_object"]
    filtering["scene_pc"] = ((scene - frame["position"])
        @ rotation(frame["quaternion_wxyz"])).tolist()
    result = tools.call(
        "grasps", gripper_id=tools.config.gripper_id, points=cloud["points"],
        frame_id=cloud["frame_id"], num_grasps=args.get("num_grasps", 32),
        top_k=args.get("top_k", 16), deadline_seconds=tools.config.deadline_seconds, **filtering,
    )
    data, request_id, versions = result.data, result.request_id, result.versions
    if data.get("frame_id") != cloud["frame_id"] or not isinstance(data.get("grasps"), list):
        raise ToolError("Grasp response has a mismatched frame or missing grasps")
    candidates = []
    prediction_indices = data.get("prediction_indices", list(range(len(data["grasps"]))))
    for prediction_index, item in enumerate(data["grasps"]):
        if not isinstance(item, dict) or "pose" not in item:
            raise ToolError("Malformed grasp candidate")
        predicted_pose = pose(item["pose"])
        world_grasp = compose(cloud["world_from_object"], predicted_pose)
        world_tool = compose(world_grasp, inverse(tools.config.tool_from_grasp))
        approach = rotation(world_grasp["quaternion_wxyz"])[:, 2]
        pregrasp = {**world_tool, "position": (np.asarray(world_tool["position"]) - 0.08 * approach).tolist()}
        candidates.append({**item, "prediction_index": prediction_indices[prediction_index], "world_tool_pose": world_tool,
                           "world_grasp_pose": world_grasp,
                           "approach_direction_world": approach.tolist(),
                           "pregrasp_world_tool_pose": pregrasp})
        if tools.config.grasp_contact_center is not None:
            candidates[-1]["pad_contact_center_world"] = (
                np.asarray(world_grasp["position"])
                + rotation(world_grasp["quaternion_wxyz"]) @ tools.config.grasp_contact_center
            ).tolist()
    output = {
        **data, "grasps": candidates, "request_id": request_id,
        "versions": versions, "world_from_object": cloud["world_from_object"],
        "points_ref": args.get("points_ref"), "scene_points_ref": args.get("scene_points_ref"),
        "candidate_order": "model_order",
        "pose_convention": "world_tool_pose targets the registered tool link; native grasp +Z is approach, +X is jaw closing axis. Pregrasp retracts 0.08m along negative approach.",
    }
    reference = tools.artifacts.put("grasps", output)
    output["grasp_ref"] = reference
    scene = {"clouds": [{"label": args.get("points_ref", "grasp input"),
                         "points": np.asarray(cloud["points"]) @ rotation(cloud["world_from_object"]["quaternion_wxyz"]).T
                         + cloud["world_from_object"]["position"]}],
             "source": "grasp input", "grasps": candidates,
             "grasp_contact_center": tools.config.grasp_contact_center,
             "grasp_max_width": tools.config.grasp_max_width}
    if not candidates:
        return ToolResult("error", output, "No grasps returned after generation and collision filtering; inspect collision_filter or refresh perception", scene=scene)
    return ToolResult("success", output, images=(
        grasp_preview(cloud["points"], candidates, frame_id=cloud["frame_id"]),
    ), scene=scene)



def grasp_targets(tools, reference, indices=None):
    candidates = tools.artifacts.get(reference, "grasps")["grasps"]
    indices = list(range(len(candidates))) if indices is None else indices
    if not indices or any(type(index) is not int or not 0 <= index < len(candidates) for index in indices):
        raise ToolError("Grasp indices are empty or outside the candidate list")
    return [pose(candidates[index]["world_tool_pose"]) for index in indices]
