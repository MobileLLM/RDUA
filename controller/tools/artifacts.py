"""Bounded episode-local storage for masks, point clouds, and service outputs."""

from collections import OrderedDict
from copy import deepcopy

import numpy as np

from .geometry import pose
from .protocol import ToolError


class ArtifactStore:
    def __init__(self, max_entries=256):
        if type(max_entries) is not int or max_entries < 1:
            raise ValueError("max_entries must be a positive integer")
        self.max_entries = max_entries
        self._entries = OrderedDict()
        self._counter = 0

    def put(self, kind, value):
        self._counter += 1
        reference = f"{kind}_{self._counter}"
        self._entries[reference] = (kind, deepcopy(value))
        while len(self._entries) > self.max_entries:
            self._entries.popitem(last=False)
        return reference

    def get(self, reference, kind):
        if reference not in self._entries:
            raise ToolError(f"Unknown or expired artifact: {reference}")
        actual_kind, value = self._entries[reference]
        if actual_kind != kind:
            raise ToolError(f"Artifact {reference} is {actual_kind}, expected {kind}")
        self._entries.move_to_end(reference)
        return deepcopy(value)

    def store_points(self, points, *, frame_id, world_from_object, observation_step=None):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) < 32 or not np.isfinite(points).all():
            raise ToolError("Point clouds require at least 32 finite xyz points in metres")
        if len(points) > 16384:
            points = points[np.linspace(0, len(points) - 1, 16384, dtype=int)]
        return self.put("points", {
            "points": points.tolist(), "frame_id": frame_id,
            "world_from_object": pose(world_from_object),
            "observation_step": observation_step,
        })
