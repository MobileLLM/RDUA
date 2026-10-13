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
    "approach_depth": {"type": "number", "minimum": 0, "maximum": 0.04, "default": 0},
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
        "When contact calibration is available, candidates with observed points in the closing "
        "region are listed first; observed_contact_support is only an occupancy check, not proof "
        "of an antipodal grasp or collision clearance. Prefer supported candidates. If all lack "
        "support, refresh perception or request more samples before executing. "
        "approach_depth optionally advances learned candidates along their own +Z approach in "
        "metres (0-0.04, default 0). Use a small evidence-based value, such as 0.01, only for a "
        "shallow prediction; do not apply a blanket 2-4cm offset. The adjusted grasp_ref includes "
        "this depth for subsequent planning, pregrasp, and placement; do not add it again. "
        "Depth-adjusted confidence is the original model score, not a new quality evaluation. "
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
    depth = args.get("approach_depth", 0)
    if type(depth) not in (int, float) or not np.isfinite(depth) or not 0 <= depth <= 0.04:
        raise ToolError("approach_depth must be between 0 and 0.04 metres")
    if depth and strategy != "learned":
        raise ToolError("approach_depth applies only to learned grasps")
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
    for prediction_index, item in enumerate(data["grasps"]):
        if not isinstance(item, dict) or "pose" not in item:
            raise ToolError("Malformed grasp candidate")
        predicted_pose = pose(item["pose"])
        adjusted_pose = compose(predicted_pose, {
            "position": [0, 0, depth], "quaternion_wxyz": [1, 0, 0, 0],
        })
        item = {**item, "pose": adjusted_pose, "prediction_index": prediction_index,
                "approach_depth_m": depth}
        if depth:
            item["predicted_pose"] = predicted_pose
        world_grasp = compose(cloud["world_from_object"], adjusted_pose)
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
        if tools.config.grasp_contact_center is not None and tools.config.grasp_max_width is not None:
            candidates[-1]["observed_contact_support"] = contact_support(
                cloud["points"], adjusted_pose, tools.config.grasp_contact_center, tools.config.grasp_max_width)
    if strategy == "learned":
        # Keep the model order within each group. Sparse/occluded surfaces can
        # miss real contacts, so retain unsupported candidates with diagnostics.
        candidates.sort(key=lambda candidate: not candidate.get("observed_contact_support", {}).get("supported", True))
    output = {
        **data, "grasps": candidates, "request_id": request_id,
        "versions": versions, "world_from_object": cloud["world_from_object"],
        "points_ref": args.get("points_ref"),
        "candidate_order": "observed_contact_support_then_model_order" if strategy == "learned" else "generated_order",
        "pose_convention": "world_tool_pose targets the registered tool link; native grasp +Z is approach, +X is jaw closing axis. Pregrasp retracts 0.08m along negative approach.",
    }
    if candidates and all(candidate.get("observed_contact_support", {}).get("supported") is False
                          for candidate in candidates):
        output["contact_support_warning"] = (
            "No candidate has observed points in its closing region. Refresh perception or sample more "
            "grasps; use approach_depth only if geometry supports deeper insertion. Do not assume contact.")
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


def contact_support(points, grasp_pose, contact_center, max_width):
    """Coarse observed occupancy around the calibrated jaw-closing segment.

    The 10mm Y/Z half extent is a screening tolerance, not a collision model.
    It deliberately does not claim two-sided contact or reconstruct hidden faces.
    """
    local = ((np.asarray(points) - grasp_pose["position"])
             @ rotation(grasp_pose["quaternion_wxyz"]) - contact_center)
    half_extents = np.array([max_width / 2, 0.01, 0.01])
    inside = np.all(np.abs(local) <= half_extents, axis=1)
    count = int(np.count_nonzero(inside))
    gap = float(np.min(np.linalg.norm(np.maximum(np.abs(local) - half_extents, 0), axis=1)))
    return {"supported": count >= 3, "point_count": count, "nearest_region_gap_m": gap,
            "region_half_extents_m": half_extents.tolist(),
            "note": "Observed occupancy only; not antipodal contact, retention, or collision validation."}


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
