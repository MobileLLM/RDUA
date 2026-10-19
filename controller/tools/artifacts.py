"""Bounded episode-local storage for masks, point clouds, and service outputs."""

from collections import OrderedDict
from copy import deepcopy

import numpy as np

from .geometry import pose, rotation
from .protocol import ToolError


class ArtifactStore:
    def __init__(self, max_entries=256):
        if type(max_entries) is not int or max_entries < 1:
            raise ValueError("max_entries must be a positive integer")
        self.max_entries = max_entries
        self._entries = OrderedDict()
        self._world_points = {}
        self._counter = 0

    def list(self):
        """List references and kinds without copying large payloads."""
        return [{"ref": ref, "kind": entry[0]} for ref, entry in self._entries.items()]

    def put(self, kind, value):
        self._counter += 1
        reference = f"{kind}_{self._counter}"
        self._entries[reference] = (kind, deepcopy(value))
        while len(self._entries) > self.max_entries:
            expired, _ = self._entries.popitem(last=False)
            self._world_points.pop(expired, None)
        return reference

    def get(self, reference, kind):
        if reference not in self._entries:
            raise ToolError(f"Unknown or expired artifact: {reference}")
        actual_kind, value = self._entries[reference]
        if actual_kind != kind:
            raise ToolError(f"Artifact {reference} is {actual_kind}, expected {kind}")
        self._entries.move_to_end(reference)
        return deepcopy(value)

    def world_points(self, reference):
        """Return a world-frame array copy, caching conversion until eviction."""
        if reference not in self._entries:
            raise ToolError(f"Unknown or expired artifact: {reference}")
        kind, cloud = self._entries[reference]
        if kind != "points":
            raise ToolError(f"Artifact {reference} is {kind}, expected points")
        self._entries.move_to_end(reference)
        if reference not in self._world_points:
            frame = cloud["world_from_object"]
            self._world_points[reference] = (
                np.asarray(cloud["points"]).reshape(-1, 3) @ rotation(frame["quaternion_wxyz"]).T
                + frame["position"])
        return self._world_points[reference].copy()

    def store_points(self, points, *, frame_id, world_from_object, observation_step=None, min_points=32):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) < min_points or not np.isfinite(points).all():
            raise ToolError(f"Point clouds require at least {min_points} finite xyz points in metres")
        if len(points) > 16384:
            points = points[np.linspace(0, len(points) - 1, 16384, dtype=int)]
        return self.put("points", {
            "points": points.tolist(), "frame_id": frame_id,
            "world_from_object": pose(world_from_object),
            "observation_step": observation_step,
        })
