"""Synchronized RGB-D segmentation and world-space fusion across cameras."""

import numpy as np

from ..geometry import rotation
from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import TEXT, arguments
from .sam3 import sam3


MULTIVIEW = arguments({
    "cameras": {"type": "array", "items": TEXT, "minItems": 2, "maxItems": 4, "uniqueItems": True},
    "text": {**TEXT, "maxLength": 512},
    "object_indices": {"type": "object", "additionalProperties": {"type": "integer", "minimum": 0}},
    "confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1},
    "voxel_size": {"type": "number", "minimum": 0.0005, "maximum": 0.01},
}, ("cameras", "text"))


def definition(tools):
    return ToolDefinition(
        "multiview", "Segment the same object in 2-4 current calibrated RGB-D cameras and fuse "
        "visible surfaces in world coordinates. Returns points_ref for grasp and per-view previews. "
        "All cameras use one simulation observation. Empty/occluded views are reported; at least "
        "two usable views are required. Ambiguous detections require explicit object_indices per "
        "camera after inspecting previews; never combines multiple objects automatically. "
        "Voxel deduplication balances overlapping views; hidden geometry is not reconstructed.",
        MULTIVIEW, lambda args, context: PerceptionExecution(lambda obs: multiview(tools, args, obs)),
    )


def fuse_clouds(clouds, voxel_size):
    points = np.concatenate([
        np.asarray(cloud["points"]) @ rotation(cloud["world_from_object"]["quaternion_wxyz"]).T
        + cloud["world_from_object"]["position"] for cloud in clouds
    ])
    _, indices, counts = np.unique(np.floor(points / voxel_size).astype(np.int64),
                                   axis=0, return_inverse=True, return_counts=True)
    fused = np.zeros((len(counts), 3))
    np.add.at(fused, indices, points)
    return fused / counts[:, None]


def multiview(tools, args, obs):
    clouds, views, previews = [], [], []
    selections = args.get("object_indices", {})
    if set(selections) - set(args["cameras"]):
        raise ToolError("object_indices contains a camera not included in cameras")
    ambiguous = False
    for camera in args["cameras"]:
        result = sam3(tools, {"camera": camera, "text": args["text"], "max_objects": 8,
                             "confidence_threshold": args.get("confidence_threshold", 0.5)}, obs)
        previews.extend(result.images)
        objects = result.output["objects"]
        view = {"camera": camera, "objects": objects}
        views.append(view)
        if not objects:
            view["excluded"] = "No detection"
            continue
        if len(objects) != 1 and camera not in selections:
            view["excluded"] = "Ambiguous detection: select object_indices explicitly"
            ambiguous = True
            continue
        index = selections.get(camera, 0)
        if index >= len(objects):
            raise ToolError(f"object_indices[{camera}] is outside detected objects")
        selected = objects[index]
        if "points_ref" not in selected:
            view["excluded"] = selected.get("points_unavailable", "Missing depth")
            continue
        view["selected_index"] = index
        clouds.append(tools.artifacts.get(selected["points_ref"], "points"))
    output = {"text": args["text"], "views": views, "usable_views": len(clouds),
              "observation_step": obs.get("observation_step")}
    if ambiguous or len(clouds) < 2:
        return ToolResult("error", output, "Need at least two unambiguous calibrated views; inspect previews and retry.",
                          images=tuple(previews))
    points = fuse_clouds(clouds, args.get("voxel_size", 0.002))
    identity = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
    reference = tools.artifacts.store_points(points, frame_id="world", world_from_object=identity,
                                             observation_step=obs.get("observation_step"))
    lower, upper = np.quantile(points, [0.01, 0.99], axis=0)
    output.update(points_ref=reference, point_count=min(len(points), 16384), geometry={
        "frame_id": "world", "units": "metres", "visible_centroid": points.mean(axis=0).tolist(),
        "bounds_min": lower.tolist(), "bounds_max": upper.tolist(),
        "bounds_center": ((lower + upper) / 2).tolist(), "extent": (upper - lower).tolist(),
        "note": "Observed surfaces only; verify that selected detections identify the same object.",
    })
    return ToolResult("success", output, images=tuple(previews), scene={
        "clouds": [{"label": args["text"], "points": points}], "source": "multiview", "grasps": [],
    })
