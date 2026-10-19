"""SAM3 tool arguments, definition, and implementation."""

import base64
import binascii
import hashlib
from io import BytesIO

import numpy as np
from PIL import Image

from ..geometry import masked_points, rotation
from ..previews import segmentation_preview
from ..protocol import PerceptionExecution, ToolDefinition, ToolError, ToolResult
from ..schemas import TEXT, arguments


SAM3 = arguments({
    "camera": TEXT,
    "text": {**TEXT, "maxLength": 512},
    "texts": {"type": "array", "items": {**TEXT, "maxLength": 512}, "minItems": 1, "maxItems": 4},
    "confidence_threshold": {"type": "number", "minimum": 0, "maximum": 1},
    "max_objects": {"type": "integer", "minimum": 1, "maximum": 100},
}, ("camera",), oneOf=[
    {"required": ["text"], "not": {"required": ["texts"]}},
    {"required": ["texts"], "not": {"required": ["text"]}},
])


def definition(tools):
    """Bind this tool to an episode manipulation service and artifact store."""
    return ToolDefinition(
        "sam3", "Compatibility tool; prefer perceive for new requests. Segment objects in a current RGB camera image. Use texts (1-4 prompts) to batch "
        "multiple objects from the same observation in one call, sharing the image encoding. "
        "Batch results follow prompt order with separate objects and previews per prompt. "
        "text retains single-prompt behavior. max_objects applies per prompt. Returns mask_refs "
        "and, when calibrated depth is available, points_refs for grasp. Never invent depth.",
        SAM3, lambda args, context: PerceptionExecution(lambda obs: sam3(tools, args, obs)),
    )


def sam3(tools, args, obs):
    camera = args["camera"]
    max_objects = args.get("max_objects", 32)
    texts = [text.strip() for text in args.get("texts", [args.get("text", "")])]
    if not texts or any(not text for text in texts):
        raise ToolError("SAM3 prompts must not be blank")
    if 3 * max_objects * len(texts) > tools.artifacts.max_entries:
        raise ToolError("ArtifactStore needs at least 3 * max_objects * prompt_count entries for SAM3 masks and points")
    if camera not in obs.get("camera_rgb", {}):
        raise ToolError(f"Missing RGB image for camera {camera}")
    pixels = np.asarray(obs["camera_rgb"][camera])
    if pixels.dtype != np.uint8 or pixels.ndim != 3 or pixels.shape[2] != 3 or not pixels.size:
        raise ToolError("SAM3 requires a nonempty HxWx3 uint8 RGB image")
    batch = "texts" in args
    # Cache only exact RGB + segmentation requests within this service session.
    # Projection always uses current depth/calibration, including moving cameras.
    key = (pixels.shape, hashlib.sha256(pixels.tobytes()).digest(), tuple(texts),
           batch, args.get("confidence_threshold", 0.5), max_objects)
    cache = tools.segmentation_cache
    if key in cache:
        result = cache[key]
        cache.move_to_end(key)
    else:
        buffer = BytesIO()
        Image.fromarray(pixels).save(buffer, format="PNG")
        result = tools.call(
            "sam3_batch" if batch else "sam3", image=buffer.getvalue(),
            **({"texts": texts} if batch else {"text": texts[0]}),
            confidence_threshold=args.get("confidence_threshold", 0.5),
            max_objects=max_objects, deadline_seconds=tools.config.deadline_seconds,
        )
        cache[key] = result
        while len(cache) > 16:
            cache.popitem(last=False)
    if not batch:
        return segmentation_result(tools, {**args, "text": texts[0]}, obs, pixels, result.data, result)
    rows = result.data.get("results")
    if not isinstance(rows, list) or len(rows) != len(texts):
        raise ToolError("SAM3 batch must contain one result per prompt")
    for index, (text, row) in enumerate(zip(texts, rows)):
        if (not isinstance(row, dict) or type(row.get("index")) is not int
                or row["index"] != index or row.get("text") != text):
            raise ToolError("SAM3 batch prompt order differs from the request")
    results = [segmentation_result(tools, {**args, "text": text}, obs, pixels, row, result)
        for text, row in zip(texts, rows)]
    return ToolResult("success", {
        "camera": camera, "texts": texts,
        "results": [{**item.output, "index": index} for index, item in enumerate(results)],
        "request_id": result.request_id, "versions": result.versions,
    }, images=tuple(image for item in results for image in item.images),
        scene={"clouds": [cloud for item in results for cloud in item.scene["clouds"]],
               "source": camera, "grasps": []})


def segmentation_result(tools, args, obs, pixels, data, result):
    """Validate one prompt's masks and derive references from the same observation."""
    camera = args["camera"]
    max_objects = args.get("max_objects", 32)
    if (data.get("height"), data.get("width")) != pixels.shape[:2]:
        raise ToolError("SAM3 response dimensions differ from the input image")
    if data.get("mask_format") != "png_base64" or data.get("box_format") != "xyxy_pixels":
        raise ToolError("Unsupported SAM3 mask or box format")
    if not isinstance(data.get("objects"), list):
        raise ToolError("SAM3 response is missing objects")
    if len(data["objects"]) > max_objects:
        raise ToolError("SAM3 returned more objects than requested")
    calibration = obs.get("camera_calibration", {}).get(camera, tools.config.camera_calibrations.get(camera))
    depth = obs.get("camera_depth", {}).get(camera)
    objects = []
    detections = []
    clouds = []
    for index, item in enumerate(data["objects"]):
        try:
            raw = base64.b64decode(item["mask"], validate=True)
            with Image.open(BytesIO(raw)) as image:
                if image.format != "PNG" or image.size != (pixels.shape[1], pixels.shape[0]):
                    raise ValueError("mask must be a PNG matching the camera resolution")
                mask = np.asarray(image.convert("L")) > 0
            score, box = float(item["score"]), np.asarray(item["box"], dtype=float)
            if not 0 <= score <= 1 or box.shape != (4,) or not np.isfinite(box).all():
                raise ValueError("invalid mask score or bounding box")
        except (KeyError, TypeError, ValueError, OSError, binascii.Error) as exc:
            raise ToolError(f"Malformed SAM3 object: {exc}") from exc
        mask_ref = tools.artifacts.put("mask", {"camera": camera, "mask": mask})
        summary = {"index": index, "score": score, "box": box.tolist(), "mask_ref": mask_ref}
        if depth is None or calibration is None:
            summary["points_unavailable"] = "Aligned camera_depth and camera calibration are required"
        else:
            try:
                points, world_from_camera = masked_points(depth, mask, calibration)
                summary["points_ref"] = tools.artifacts.store_points(
                    points, frame_id=camera, world_from_object=world_from_camera,
                    observation_step=obs.get("observation_step"),
                )
                scene_points, scene_frame = masked_points(depth, ~mask, calibration,
                    min_points=0, erode=False)
                summary["scene_points_ref"] = tools.artifacts.store_points(
                    scene_points, frame_id=camera, world_from_object=scene_frame,
                    observation_step=obs.get("observation_step"), min_points=0)
                summary["scene_point_count"] = len(scene_points)
                summary["point_count"] = len(points)
                world_points = points @ rotation(world_from_camera["quaternion_wxyz"]).T + world_from_camera["position"]
                clouds.append({"label": f"{args['text']} #{index}", "points": world_points})
                lower, upper = np.quantile(world_points, [0.01, 0.99], axis=0)
                summary["geometry"] = {
                    "frame_id": "world", "units": "metres",
                    "visible_centroid": world_points.mean(axis=0).tolist(),
                    "bounds_min": lower.tolist(), "bounds_max": upper.tolist(),
                    "bounds_center": ((lower + upper) / 2).tolist(),
                    "extent": (upper - lower).tolist(),
                    "note": "Bounds cover observed surfaces only, not hidden object geometry.",
                }
            except ToolError as exc:
                summary["points_unavailable"] = str(exc)
        objects.append(summary)
        detections.append((index, mask, score, box))
    output = {
        "camera": camera, "text": args["text"], "width": data["width"], "height": data["height"],
        "observation_step": obs.get("observation_step"),
        "box_format": data["box_format"], "objects": objects,
        "request_id": result.request_id, "versions": result.versions,
    }
    return ToolResult("success", output, images=(
        segmentation_preview(pixels, detections, camera=camera, text=args["text"]),
    ), scene={"clouds": clouds, "source": camera, "grasps": []})
