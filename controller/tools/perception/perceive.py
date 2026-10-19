"""One synchronized camera/text batch, measured geometry, and object association."""

import hashlib
from io import BytesIO

import numpy as np
from PIL import Image

from ..geometry import rotation
from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolImage, ToolResult
from ..schemas import TEXT, arguments
from .association import associate
from .fusion import fuse_clouds
from .sam3 import segmentation_result


PERCEIVE = arguments({
    "cameras": {"type": "array", "items": TEXT, "minItems": 1, "maxItems": 4, "uniqueItems": True},
    "texts": {"type": "array", "items": {**TEXT, "maxLength": 512}, "minItems": 1, "maxItems": 4},
    "confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1},
    "max_objects": {"type": "integer", "minimum": 1, "maximum": 100},
    "association": {"enum": ["auto", "none"]},
    "voxel_size": {"type": "number", "minimum": 0.0005, "maximum": 0.01},
}, ("cameras", "texts"))

FUSE = arguments({
    "perception_ref": TEXT,
    "detection_ids": {"type": "array", "items": TEXT, "minItems": 2, "maxItems": 4, "uniqueItems": True},
    "voxel_size": {"type": "number", "minimum": 0.0005, "maximum": 0.01},
}, ("perception_ref", "detection_ids"))

IDENTITY = {"position": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}


def definition(tools):
    return ToolDefinition("perceive",
        "Segment 1-4 current cameras for 1-4 texts in ONE SAM3 batch request. max_objects is per "
        "camera/prompt (default 8). Returns ordered prompt results, per-view masks, and object "
        "points_refs in world metres and paired scene_points_ref clouds excluding only that object "
        "for mandatory grasp collision filtering. Other objects and support surfaces remain. Scene clouds "
        "cover associated cameras only and contain observed surfaces, not hidden geometry. Auto association conservatively fuses matching "
        "surfaces within each prompt; ambiguous detections stay separate. Single-view objects "
        "remain usable. Missing depth returns masks only. Use association=none to disable grouping. "
        "Segmentation confidence measures a mask proposal, not verified object identity. For similar "
        "items, retain multiple detections and compare visible attributes with the requested name "
        "instead of assuming a guessed color or expected location identifies the target. "
        "Inspect previews and retry with a more specific prompt or selected cameras when ambiguous. IDs are snapshot-local.",
        PERCEIVE, lambda args, context: PerceptionExecution(lambda obs: perceive(tools, args, obs)))


def fuse_definition(tools):
    return ToolDefinition("fuse_detections",
        "Fuse explicitly selected detections from one perception_ref after inspecting previews. "
        "Select the same physical object, one detection per camera and one text prompt. "
        "Uses stored snapshot geometry without a new observation or SAM3 request. Returns points_ref and scene_points_ref for grasp.",
        FUSE, lambda args, context: PerceptionExecution(lambda obs: fuse_detections(tools, args)))


def batch_segment(tools, cameras, texts, args, obs):
    pixels = []
    for camera in cameras:
        if camera not in obs.get("camera_rgb", {}):
            raise ToolError(f"Missing RGB image for camera {camera}")
        value = np.asarray(obs["camera_rgb"][camera])
        if value.dtype != np.uint8 or value.ndim != 3 or value.shape[2] != 3 or not value.size:
            raise ToolError(f"Camera {camera} requires a nonempty HxWx3 uint8 RGB image")
        pixels.append(value)
    threshold, maximum = args.get("confidence_threshold", 0.5), args.get("max_objects", 8)
    key = ("perceive", tuple((p.shape, hashlib.sha256(p.tobytes()).digest()) for p in pixels),
        tuple(texts), threshold, maximum)
    cache = tools.segmentation_cache
    if key in cache:
        response = cache[key]
        cache.move_to_end(key)
    else:
        images = []
        for value in pixels:
            buffer = BytesIO()
            Image.fromarray(value).save(buffer, format="PNG")
            images.append(buffer.getvalue())
        response = tools.call("sam3_batch", images=images, texts=texts,
            confidence_threshold=threshold, max_objects=maximum, deadline_seconds=tools.config.deadline_seconds)
    rows = response.data.get("results")
    if not isinstance(rows, list) or len(rows) != len(cameras) * len(texts):
        raise ToolError("SAM3 batch must contain one result per camera/text pair")
    for index, row in enumerate(rows):
        image_index, text_index = divmod(index, len(texts))
        if (not isinstance(row, dict) or any(type(row.get(field)) is not int for field in
                ("index", "image_index", "text_index")) or row["index"] != index
                or row["image_index"] != image_index or row["text_index"] != text_index
                or row.get("text") != texts[text_index] or not isinstance(row.get("objects"), list)
                or len(row["objects"]) > maximum):
            raise ToolError("Malformed SAM3 camera/text batch mapping or object count")
    # Budget actual detections, including masks, source clouds, output clouds, and snapshot.
    if 5 * sum(len(row["objects"]) for row in rows) + 1 > tools.artifacts.max_entries:
        raise ToolError("ArtifactStore capacity insufficient for perception; reduce max_objects, cameras, or texts")
    return pixels, response, key


def cloud_summary(tools, clouds, voxel_size, observation_step):
    points = fuse_clouds(clouds, voxel_size)
    # Sparse observations must remain graspable even when voxelization over-collapses them.
    if len(points) < 32:
        points = np.concatenate([np.asarray(cloud["points"]) @ rotation(cloud["world_from_object"]["quaternion_wxyz"]).T
            + cloud["world_from_object"]["position"] for cloud in clouds])
    reference = tools.artifacts.store_points(points, frame_id="world", world_from_object=IDENTITY,
        observation_step=observation_step)
    stored = np.asarray(tools.artifacts.get(reference, "points")["points"])
    lower, upper = np.quantile(stored, [0.01, 0.99], axis=0)
    return {"points_ref": reference, "point_count": len(stored), "geometry": {
        "frame_id": "world", "units": "metres", "visible_centroid": stored.mean(axis=0).tolist(),
        "bounds_min": lower.tolist(), "bounds_max": upper.tolist(),
        "bounds_center": ((lower + upper) / 2).tolist(), "extent": (upper - lower).tolist(),
        "note": "Observed surfaces only; hidden object geometry is not reconstructed.",
    }}, stored


def scene_summary(tools, members, observation_step):
    """Combine per-view mask complements, never subtract all detected objects."""
    references = [member.get("scene_points_ref") for member in members]
    if not all(references):
        return {"scene_points_unavailable": "Selected views lack calibrated scene depth"}
    points = np.concatenate([tools.artifacts.world_points(ref) for ref in references])
    reference = tools.artifacts.store_points(points, frame_id="world", world_from_object=IDENTITY,
        observation_step=observation_step, min_points=0)
    return {"scene_points_ref": reference,
            "scene_point_count": len(tools.artifacts.get(reference, "points")["points"])}


def camera_previews(previews):
    # ToolResult allows four images: stack prompt panels into one image per camera.
    result = []
    for camera, panels in previews.items():
        result.append(ToolImage(caption=f"Perceive {camera}; top to bottom: " + "; ".join(p.caption for p in panels),
            pixels=np.concatenate([panel.pixels for panel in panels], axis=0)))
    return tuple(result)


def perceive(tools, args, obs):
    cameras, texts = args["cameras"], [text.strip() for text in args["texts"]]
    if any(not text for text in texts):
        raise ToolError("Perception prompts must not be blank")
    pixels, response, cache_key = batch_segment(tools, cameras, texts, args, obs)
    results = [{"index": index, "text": text, "views": [], "objects": [], "ambiguities": []}
        for index, text in enumerate(texts)]
    detections = [[] for _ in texts]
    previews = {camera: [] for camera in cameras}
    snapshot = {"observation_step": obs.get("observation_step"), "detections": {}}
    for row in response.data["results"]:
        image_index, text_index = row["image_index"], row["text_index"]
        camera = cameras[image_index]
        result = segmentation_result(tools, {"camera": camera, "text": texts[text_index],
            "max_objects": args.get("max_objects", 8)}, obs, pixels[image_index], row, response)
        previews[camera].extend(result.images)
        view = {"camera": camera, "status": "ok" if result.output["objects"] else "no_detection", "detections": []}
        results[text_index]["views"].append(view)
        for item in result.output["objects"]:
            identity = f"d{row['index']}_{item['index']}"
            summary = {**item, "detection_id": identity}
            view["detections"].append(summary)
            detection = {**summary, "camera": camera}
            snapshot["detections"][identity] = {"camera": camera, "text_index": text_index,
                "points_ref": item.get("points_ref"), "scene_points_ref": item.get("scene_points_ref"), "mask_ref": item["mask_ref"]}
            if "points_ref" in item:
                cloud = tools.artifacts.get(item["points_ref"], "points")
                transform = cloud["world_from_object"]
                detection.update(world_points=np.asarray(cloud["points"]) @ rotation(transform["quaternion_wxyz"]).T
                    + transform["position"],
                    mask=tools.artifacts.get(item["mask_ref"], "mask")["mask"],
                    depth=obs["camera_depth"][camera],
                    calibration=obs.get("camera_calibration", {}).get(camera, tools.config.camera_calibrations.get(camera)))
            detections[text_index].append(detection)
    scenes = []
    for result, candidates in zip(results, detections):
        if args.get("association", "auto") == "auto":
            groups, result["ambiguities"] = associate(candidates)
        else:
            groups = [[i] for i in range(len(candidates))]
        ambiguous = {identity for row in result["ambiguities"] for identity in row["detection_ids"]}
        for group in groups:
            members = [candidates[i] for i in group]
            status = "matched" if len(group) > 1 else "unmatched"
            if any(member["detection_id"] in ambiguous for member in members):
                status = "ambiguous"
            summary = {"object_id": f"o{result['index']}_{len(result['objects'])}",
                "detection_ids": [member["detection_id"] for member in members],
                "cameras": [member["camera"] for member in members], "association_status": status}
            clouds = [tools.artifacts.get(member["points_ref"], "points") for member in members if "points_ref" in member]
            if clouds:
                geometry, points = cloud_summary(tools, clouds, args.get("voxel_size", 0.002), obs.get("observation_step"))
                summary.update(geometry)
                summary.update(scene_summary(tools, members, obs.get("observation_step")))
                scenes.append({"label": f"{result['text']} {summary['object_id']}", "points": points})
            else:
                summary["points_unavailable"] = members[0]["points_unavailable"]
            result["objects"].append(summary)
    perception_ref = tools.artifacts.put("perception", snapshot)
    # Only cache fully validated segmentation. Depth/calibration are never cached.
    tools.segmentation_cache[cache_key] = response
    while len(tools.segmentation_cache) > 16:
        tools.segmentation_cache.popitem(last=False)
    return ToolResult("success", {"perception_ref": perception_ref, "observation_step": obs.get("observation_step"),
        "cameras": cameras, "texts": texts, "frame_id": "world", "units": "metres", "results": results,
        "request_id": response.request_id, "versions": response.versions},
        images=camera_previews(previews), scene={"clouds": scenes, "source": "perceive", "grasps": []})


def fuse_detections(tools, args):
    snapshot = tools.artifacts.get(args["perception_ref"], "perception")
    try:
        selected = [snapshot["detections"][identity] for identity in args["detection_ids"]]
    except KeyError as exc:
        raise ToolError("Detection does not belong to this perception snapshot") from exc
    if len({item["camera"] for item in selected}) != len(selected) or len({item["text_index"] for item in selected}) != 1:
        raise ToolError("Select one detection per camera from the same text prompt")
    if any(item["points_ref"] is None for item in selected):
        raise ToolError("Selected detection has no calibrated depth cloud")
    clouds = [tools.artifacts.get(item["points_ref"], "points") for item in selected]
    summary, points = cloud_summary(tools, clouds, args.get("voxel_size", 0.002), snapshot["observation_step"])
    summary.update(scene_summary(tools, selected, snapshot["observation_step"]))
    return ToolResult("success", {**summary, "perception_ref": args["perception_ref"],
        "detection_ids": args["detection_ids"], "observation_step": snapshot["observation_step"],
        "association_status": "manual"}, scene={"clouds": [{"label": "Selected object", "points": points}],
            "source": "fuse_detections", "grasps": []})
