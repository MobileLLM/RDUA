"""Deterministic derived images for actor evidence and the viewer timeline."""

import numpy as np
from PIL import Image, ImageDraw

from .geometry import rotation
from .protocol import ToolImage


COLORS = ((80, 220, 175), (255, 180, 70), (110, 170, 255), (230, 130, 235))


def segmentation_preview(pixels, detections, *, camera, text):
    overlay = pixels.astype(float).copy()
    for index, mask, score, box in detections:
        color = np.asarray(COLORS[index % len(COLORS)])
        overlay[mask] = overlay[mask] * 0.55 + color * 0.45
    image = Image.fromarray(overlay.astype(np.uint8))
    draw = ImageDraw.Draw(image)
    for index, mask, score, box in detections:
        x0, y0, x1, y1 = box
        color = COLORS[index % len(COLORS)]
        # Clip service boxes for drawing only; preserve the reported geometry.
        x0, x1 = sorted(np.clip([x0, x1], 0, image.width - 1))
        y0, y1 = sorted(np.clip([y0, y1], 0, image.height - 1))
        draw.rectangle((x0, y0, x1, y1), outline=color, width=2)
        draw.text((x0 + 3, y0 + 3), f"#{index} {score:.2f}", fill=(255, 255, 255),
                  stroke_width=1, stroke_fill=(0, 0, 0))
    image.thumbnail((960, 720))
    return ToolImage(f'SAM3 "{text}" / {camera} / {len(detections)} detections', np.asarray(image))


def grasp_preview(points, candidates, *, frame_id):
    """Plot native grasp axes in the cloud frame; never imply jaw/collision geometry."""
    cloud = np.asarray(points, dtype=float)
    cloud = cloud[np.linspace(0, len(cloud) - 1, min(len(cloud), 2048), dtype=int)]
    selected = candidates[:8]
    scale = max(float(np.max(np.ptp(cloud, axis=0))) * 0.15, 0.015)
    axes = []
    for candidate in selected:
        pose = candidate["pose"]
        origin = np.asarray(pose["position"], dtype=float)
        ends = origin + rotation(pose["quaternion_wxyz"]).T * scale
        axes.append((origin, ends))
    all_points = np.concatenate([cloud] + [np.vstack((origin, ends)) for origin, ends in axes])
    center = (all_points.min(axis=0) + all_points.max(axis=0)) / 2
    span = max(float(np.max(np.ptp(all_points, axis=0))), 0.02) * 1.2
    image = Image.new("RGB", (960, 390), (15, 23, 36))
    draw = ImageDraw.Draw(image)
    draw.text((16, 12), f"Grasp candidates in {frame_id} frame | showing {len(selected)}/{len(candidates)}", fill="white")
    draw.text((16, 31), "Native axes: X red, Y green, Z blue. Pose proposals only; collisions unchecked.", fill=(170, 190, 210))
    for panel, (a, b, label) in enumerate(((0, 1, "XY"), (0, 2, "XZ"), (1, 2, "YZ"))):
        def project(point):
            return (panel * 320 + 160 + (point[a] - center[a]) / span * 280,
                    210 - (point[b] - center[b]) / span * 280)

        draw.text((panel * 320 + 16, 57), f"{label} | span {span:.3f} m", fill=(190, 205, 225))
        for point in cloud:
            x, y = project(point)
            draw.ellipse((x - 1, y - 1, x + 1, y + 1), fill=(100, 130, 150))
        for index, (origin, ends) in enumerate(axes):
            x, y = project(origin)
            for end, color in zip(ends, ((255, 100, 100), (90, 230, 140), (100, 165, 255))):
                draw.line((x, y, *project(end)), fill=color, width=2)
            draw.ellipse((x - 3, y - 3, x + 3, y + 3), fill="white")
            draw.text((x + 4, y + 4), str(index), fill="white")
    draw.text((16, 368), "Candidate IDs match the grasp result; views are orthographic, not camera images.", fill=(170, 190, 210))
    return ToolImage(f"Grasp candidates 0-{len(selected) - 1} / {frame_id} / XY, XZ, YZ", np.asarray(image))
