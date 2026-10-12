"""Grasp tool arguments, definition, and implementation."""

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry import compose, inverse, pose, rotation
from ..previews import grasp_preview
from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import POSE, POSITION, TEXT, arguments


GRASP = arguments({
    "points_ref": TEXT,
    "points": {"type": "array", "items": POSITION, "minItems": 32, "maxItems": 16384},
    "frame_id": TEXT,
    "world_from_object": POSE,
    "num_grasps": {"type": "integer", "minimum": 1, "maximum": 128},
    "top_k": {"type": "integer", "minimum": 1, "maximum": 64},
    "strategy": {"enum": ["learned", "axis_aligned_box"], "default": "learned"},
}, oneOf=[
    {"required": ["points_ref"], "not": {"anyOf": [
        {"required": ["points"]}, {"required": ["world_from_object"]}, {"required": ["frame_id"]},
    ]}},
    {"required": ["points", "frame_id", "world_from_object"], "not": {"required": ["points_ref"]}},
])


def definition(tools):
    """Bind this tool to an episode manipulation service and artifact store."""
    return ToolDefinition(
        "grasp", "Generate candidate grasps from a points_ref or measured point cloud in metres. "
        "Returns grasp_ref and world_tool_pose candidates for ik/trajectory. Does not move or close "
        "the gripper; grasp candidates are collision unchecked. strategy=learned is the default. "
        "strategy=axis_aligned_box uses observed world bounds and calibrated finger pads for "
        "an upright, world-axis-aligned box with visible top and sides. It generates horizontal "
        "jaw axes and downward tilted approaches, with radial approaches first to reduce wrist "
        "folding. Prefer earlier feasible candidates rather than the shortest joint path alone. "
        "For a box on a horizontal support, screen a small vertical clearance using trajectory "
        "with offset_world=[0,0,0.04], then descend with cartesian=true. Long tilted pregrasps "
        "can prevent the approach or later carrying. Do not use axis_aligned_box for rotated, "
        "irregular, or heavily occluded objects. Only learned and axis_aligned_box strategies are allowed. "
        "pad_contact_center_world is the calibrated pad center, not the tool origin. "
        "Confidence ranks predicted grasp quality, not robot reachability. Trajectory planning "
        "checks reachability and path clearance; a separate IK check is optional. If no "
        "candidates are reachable, request more learned samples and a larger top_k or refresh "
        "the point cloud from another view.",
        GRASP, lambda args, context: PerceptionExecution(lambda obs: grasp(tools, args)),
    )


def grasp(tools, args):
    if "points_ref" in args:
        cloud = tools.artifacts.get(args["points_ref"], "points")
    else:
        cloud = {
            "points": args["points"], "frame_id": args["frame_id"],
            "world_from_object": pose(args["world_from_object"]),
        }
    strategy = args.get("strategy", "learned")
    if strategy not in {"learned", "axis_aligned_box"}:
        raise ToolError(f"Unknown grasp strategy: {strategy}")
    if any(key in args for key in (
        "approach_direction_world", "closing_axis_world", "contact_offset_world",
    )):
        raise ToolError("Explicit grasp axes and contact offsets are not allowed")
    if strategy == "axis_aligned_box":
        data = box_grasps(tools, cloud)
        data["grasps"] = data["grasps"][:min(args.get("num_grasps", 32), args.get("top_k", 16))]
        request_id, versions = None, {}
    else:
        result = tools.call(
            "grasps", gripper_id=tools.config.gripper_id, points=cloud["points"],
            frame_id=cloud["frame_id"], num_grasps=args.get("num_grasps", 32),
            top_k=args.get("top_k", 16), deadline_seconds=tools.config.deadline_seconds,
        )
        data, request_id, versions = result.data, result.request_id, result.versions
    if data.get("frame_id") != cloud["frame_id"] or not isinstance(data.get("grasps"), list):
        raise ToolError("Grasp response has a mismatched frame or missing grasps")
    candidates = []
    for item in data["grasps"]:
        if not isinstance(item, dict) or "pose" not in item:
            raise ToolError("Malformed grasp candidate")
        world_grasp = compose(cloud["world_from_object"], item["pose"])
        world_tool = compose(world_grasp, inverse(tools.config.tool_from_grasp))
        approach = rotation(world_grasp["quaternion_wxyz"])[:, 2]
        pregrasp = {**world_tool, "position": (np.asarray(world_tool["position"]) - 0.08 * approach).tolist()}
        candidates.append({**item, "world_tool_pose": world_tool,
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
        "points_ref": args.get("points_ref"),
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
        return ToolResult("error", output, "No grasps generated", scene=scene)
    return ToolResult("success", output, images=(
        grasp_preview(cloud["points"], candidates, frame_id=cloud["frame_id"]),
    ), scene=scene)


def box_grasps(tools, cloud, *, tilts=(40, 35, -40, -35)):
    """Antipodal box proposals from measured bounds and registered pad geometry."""
    contact = tools.config.grasp_contact_center
    opening = tools.config.grasp_max_width
    if contact is None or opening is None:
        raise ToolError("Box grasps require registered grasp_contact_center and grasp_max_width")
    frame = cloud["world_from_object"]
    points = np.asarray(cloud["points"]) @ rotation(frame["quaternion_wxyz"]).T + frame["position"]
    lower, upper = np.quantile(points, [0.01, 0.99], axis=0)
    extent = upper - lower
    if np.any(extent < 0.01):
        raise ToolError("Box grasp requires visible top and sides with at least 1cm extent in every axis")
    center = (lower + upper) / 2
    candidates = []
    radial = center[:2] - np.asarray(tools.config.world_from_base["position"])[:2]
    radial_yaw = np.arctan2(radial[1], radial[0])
    # Include radial approaches as well as face-aligned proposals. A modest
    # diagonal jaw angle can avoid the wrist fold imposed by axis-only grasps.
    for yaw in (radial_yaw + np.pi / 2, np.deg2rad(80), np.pi / 2, 0,
                radial_yaw + np.pi / 2 - np.pi / 12, radial_yaw + np.pi / 2 + np.pi / 12):
        closing = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        width = float(np.abs(closing[:2]) @ extent[:2])
        if width > opening - 0.005:
            continue
        horizontal = np.cross(closing, [0, 0, 1])
        for tilt in tilts:
            angle = np.deg2rad(tilt)
            approach = horizontal * np.sin(angle) + np.array([0, 0, -np.cos(angle)])
            orientation = np.column_stack((closing, np.cross(approach, closing), approach))
            q = Rotation.from_matrix(orientation).as_quat()
            world = {"position": (center - orientation @ contact).tolist(),
                     "quaternion_wxyz": [float(q[3]), *q[:3].tolist()]}
            candidates.append({"pose": compose(inverse(frame), world),
                               "source": "observed_box_and_registered_pads", "tilt_degrees": tilt,
                               "closing_axis_world": closing.tolist(),
                               "collision_status": "unchecked"})
    if not candidates:
        raise ToolError("Observed box is wider than the registered gripper opening")
    return {"frame_id": cloud["frame_id"], "grasps": candidates,
            "assumption": "Upright axis-aligned box; observed surface bounds approximate full dimensions"}


def grasp_targets(tools, reference, indices=None):
    candidates = tools.artifacts.get(reference, "grasps")["grasps"]
    indices = list(range(len(candidates))) if indices is None else indices
    if not indices or any(type(index) is not int or not 0 <= index < len(candidates) for index in indices):
        raise ToolError("Grasp indices are empty or outside the candidate list")
    return [pose(candidates[index]["world_tool_pose"]) for index in indices]
