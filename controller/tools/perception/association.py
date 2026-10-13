"""Conservative same-prompt association of measured world-space surfaces."""

import numpy as np
from scipy.spatial import cKDTree

from ..geometry import rotation


# Independent of fusion voxel size: these measure agreement, not output density.
DISTANCE_M = 0.008
MIN_OVERLAP = 0.3


def reprojection_agrees(points, target):
    """Veto matches contradicted by visible depth/mask evidence in another view."""
    calibration = target["calibration"]
    transform = calibration["world_from_camera"]
    camera = (points - transform["position"]) @ rotation(transform["quaternion_wxyz"])
    projected = camera @ np.asarray(calibration["intrinsics"]).T
    valid = camera[:, 2] > 0
    pixels = np.zeros((len(points), 2), dtype=int)
    pixels[valid] = np.rint(projected[valid, :2] / projected[valid, 2, None]).astype(int)
    height, width = target["mask"].shape
    x, y = pixels.T
    valid &= (x >= 0) & (x < width) & (y >= 0) & (y < height)
    x, y, z = x[valid], y[valid], camera[valid, 2]
    depth = np.asarray(target["depth"])[y, x]
    measured = np.isfinite(depth) & (depth > calibration.get("near_m", 0)) & (depth < calibration["far_m"])
    # A surface behind measured depth is occluded, so it supplies no evidence.
    visible = measured & (z <= depth + DISTANCE_M)
    if not np.any(visible):
        return True
    support = target["mask"][y, x] & (np.abs(depth - z) <= DISTANCE_M)
    return np.mean(support[visible]) >= 0.7


def compatible(left, right):
    if left["camera"] == right["camera"] or "world_points" not in left or "world_points" not in right:
        return False
    a, b = left["world_points"], right["world_points"]
    if np.any(a.min(axis=0) > b.max(axis=0) + DISTANCE_M) or np.any(b.min(axis=0) > a.max(axis=0) + DISTANCE_M):
        return False
    if (np.mean(cKDTree(b).query(a)[0] <= DISTANCE_M) < MIN_OVERLAP
            or np.mean(cKDTree(a).query(b)[0] <= DISTANCE_M) < MIN_OVERLAP):
        return False
    return reprojection_agrees(a, right) and reprojection_agrees(b, left)


def associate(detections):
    """Merge only complete, camera-unique components; preserve competing matches."""
    adjacency = {i: set() for i in range(len(detections))}
    for i, left in enumerate(detections):
        for j in range(i + 1, len(detections)):
            if compatible(left, detections[j]):
                adjacency[i].add(j)
                adjacency[j].add(i)
    groups, ambiguities, visited = [], [], set()
    for i in adjacency:
        if i in visited:
            continue
        component, pending = set(), [i]
        while pending:
            current = pending.pop()
            if current not in component:
                component.add(current)
                pending.extend(adjacency[current] - component)
        visited |= component
        members = sorted(component)
        if all(component - {j} <= adjacency[j] for j in component):
            groups.append(members)
        else:
            ambiguities.append({"detection_ids": [detections[j]["detection_id"] for j in members],
                "reason": "Competing or inconsistent cross-camera matches; detections kept separate"})
            groups.extend([[j] for j in members])
    return groups, ambiguities
