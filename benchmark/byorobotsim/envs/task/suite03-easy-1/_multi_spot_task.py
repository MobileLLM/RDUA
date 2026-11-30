"""Shared seeded markers and contact rules for selective and ordered spot wiping."""

from __future__ import annotations

from dataclasses import replace
from typing import Any, Mapping

from gymnasium import spaces
import mujoco
import numpy as np

from byorobotsim.sim import TaskEvaluation
from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.spatial import compose_transform, quat_from_rotation_matrix
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody, WorkspaceFrame

from .._observations import frame_space
from ._wiping_task import WipingTask


class MultiSpotWipingTask(WipingTask):
    """Clean whole target disks and fail on any contact with a forbidden disk."""

    SPOT_COLORS: tuple[str, ...] = ()
    ORDERED = False
    CELL_M = .05
    SPOT_RADIUS_RANGE_M = (.015, .025)
    SPOT_SEPARATION_M = .14

    @classmethod
    def sample_spots(cls, half: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        """Sample equal-sized color distributions with enough clearance for safe wiping."""
        spots = []
        limit = half[:2] - cls.PAD_DIAMETER_M / 2 - .01
        for _ in cls.SPOT_COLORS:
            radius = float(rng.uniform(*cls.SPOT_RADIUS_RANGE_M))
            for _ in range(2048):
                center = rng.uniform(-limit, limit)
                if all(np.linalg.norm(center - spot[:2]) >= cls.SPOT_SEPARATION_M for spot in spots):
                    spots.append(np.array([*center, radius]))
                    break
            else:
                raise ValueError("Unable to place separated wiping spots on this plate")
        return np.asarray(spots)

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Create every marker using exactly the same seeded sampling as episode reset."""
        half = np.asarray(workspace.fixtures["slanted_surface"].size_m) / 2
        pose = workspace.frame_world_pose(WorkspaceFrame("slanted_surface"))
        visuals = tuple(GeometrySpec(
            f"spot_{index}", "cylinder", (float(radius), .0001),
            transform=compose_transform(*pose, (float(u), float(v), float(half[2] + .0002)), (1., 0., 0., 0.)),
            rgba=cls.COLORS[cls.SPOT_COLORS[index]],
        ) for index, (u, v, radius) in enumerate(cls.sample_spots(half, np.random.default_rng(seed))))
        markers = WorkspaceBody("wipe_spots", visuals=visuals)
        return replace(workspace, fixtures={**workspace.fixtures, markers.id: markers})

    def __init__(self, **kwargs: Any) -> None:
        """Bind all removable markers and expose frames of currently forbidden spots."""
        super().__init__(**kwargs)
        self._spots = np.zeros((len(self.SPOT_COLORS), 3))
        self._cleared = np.zeros(len(self.SPOT_COLORS), dtype=bool)
        model = self.runtime.model
        body = model.body(self.runtime.workspace_body_ids["wipe_spots"]).name
        self._markers = np.array([model.geom(f"{body}/geom/spot_{index}").id
                                  for index in range(len(self.SPOT_COLORS))])
        self.extend_observation_space({"forbidden_frame": spaces.Sequence(frame_space(), stack=True)})

    def _remaining_indices(self) -> list[int]:
        """Return uncleared goals in the required order, or all remaining red goals."""
        return [index for index, color in enumerate(self.SPOT_COLORS)
                if not self._cleared[index] and (self.ORDERED or color == "red")]

    def _forbidden_indices(self) -> list[int]:
        """Protect future ordered targets or every blue distractor, including partial touch."""
        if self.ORDERED:
            return self._remaining_indices()[1:]
        return [index for index, color in enumerate(self.SPOT_COLORS) if color == "blue"]

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Restore every marker, clear violations, and reproduce the requested seed."""
        super().on_reset(options)
        self._spots[:] = self.sample_spots(self._half, self.np_random)
        self._cleared[:] = False
        model, data = self.runtime.model, self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        quaternion = data.xquat[int(model.geom_bodyid[self._surface])]
        for index, (u, v, radius) in enumerate(self._spots):
            marker = self._markers[index]
            position = data.geom_xpos[self._surface] + rotation @ np.array([u, v, self._half[2] + .0002])
            model.geom_sameframe[marker] = 0
            model.geom_pos[marker] = position
            model.geom_quat[marker] = quaternion
            model.geom_size[marker, :2] = (radius, .0001)
            model.geom_rgba[marker] = self.COLORS[self.SPOT_COLORS[index]]
            data.geom_xpos[marker] = position
            data.geom_xmat[marker] = rotation.ravel()

    def _sample_contact(self) -> None:
        """Check every forbidden footprint before accepting any same-tick target clearing."""
        if self._failure_reason:
            return
        contacts = self._surface_contacts()
        forbidden = self._forbidden_indices()
        touched = set()
        covered = set()
        for _, point in contacts:
            touched.update(index for index in forbidden
                           if np.linalg.norm(point[:2] - self._spots[index, :2]) <= self._spots[index, 2])
        model, data = self.runtime.model, self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        origin = data.geom_xpos[self._surface]

        def touches_disk(polygon: np.ndarray, spot: np.ndarray) -> bool:
            """Detect disk overlap with any part of a convex contact footprint."""
            if not len(polygon):
                return False
            edges = np.roll(polygon, -1, axis=0) - polygon
            delta = spot[:2] - polygon
            cross = edges[:, 0] * delta[:, 1] - edges[:, 1] * delta[:, 0]
            area = np.sum(polygon[:, 0] * edges[:, 1] - polygon[:, 1] * edges[:, 0])
            if area > 1e-16 and np.all(cross >= -1e-12):
                return True
            lengths = np.sum(edges * edges, axis=1)
            ratio = np.clip(np.sum(delta * edges, axis=1) / np.maximum(lengths, 1e-30), 0., 1.)
            nearest = polygon + ratio[:, None] * edges
            return bool(np.any(np.linalg.norm(nearest - spot[:2], axis=1) <= spot[2] + 1e-9))

        def contact_hull(points: list[np.ndarray]) -> np.ndarray:
            """Include the interior of a flat robot contact manifold, not just its vertices."""
            ordered = sorted(set(tuple(point[:2]) for point in points))
            if len(ordered) <= 2:
                return np.asarray(ordered, dtype=float).reshape(-1, 2)
            halves = []
            for sequence in (ordered, ordered[::-1]):
                hull = []
                for point in sequence:
                    while len(hull) >= 2:
                        a, b = hull[-2:]
                        cross = (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0])
                        if cross > 0:
                            break
                        hull.pop()
                    hull.append(point)
                halves.extend(hull[:-1])
            return np.asarray(halves, dtype=float)

        # Each supported finite collision geom is convex; MuJoCo also uses a
        # convex hull for mesh collisions. Never merge separate geoms' patches.
        # A protected disk between manifold points is touched by that convex face.
        convex_types = {mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_SPHERE,
                        mujoco.mjtGeom.mjGEOM_ELLIPSOID, mujoco.mjtGeom.mjGEOM_CAPSULE,
                        mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_MESH}
        robot_contacts: dict[int, list[np.ndarray]] = {}
        for other, point in contacts:
            if other not in self._pads and model.geom_type[other] in convex_types:
                robot_contacts.setdefault(other, []).append(point)
        for points in robot_contacts.values():
            footprint = contact_hull(points)
            touched.update(index for index in forbidden if touches_disk(footprint, self._spots[index]))

        for pad in {other for other, _ in contacts if other in self._pads}:
            footprint = self._pad_footprint(pad)
            touched.update(index for index in forbidden if touches_disk(footprint, self._spots[index]))
            pad_rotation = data.geom_xmat[pad].reshape(3, 3)
            radius, half_height = model.geom_size[pad, :2]
            normal = rotation[:, 2] @ pad_rotation
            for index in self._remaining_indices():
                u, v, spot_radius = self._spots[index]
                center = origin + rotation @ np.array([u, v, self._half[2]])
                local = (center - data.geom_xpos[pad]) @ pad_rotation
                if self._disk_inside_cylinder(local, spot_radius, normal, radius, half_height):
                    covered.add(index)
        # Simultaneous contact with the current and a future target must still fail.
        if touched:
            index = min(touched)
            self._failure_reason = (f"Out-of-order contact with the {self.SPOT_COLORS[index]} spot."
                                    if self.ORDERED else "Contact touched a protected blue spot.")
            return
        remaining = self._remaining_indices()
        allowed = remaining[:1] if self.ORDERED else remaining
        for index in allowed:
            if index in covered:
                self._cleared[index] = True
                model.geom_rgba[self._markers[index], 3] = 0.

    def _spot_frames(self, indices: list[int]) -> np.ndarray:
        """Convert selected surface-local spot centers to world target frames."""
        data = self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        points = np.column_stack((self._spots[indices, :2], np.full(len(indices), self._half[2])))
        frames = np.empty((len(indices), 7), dtype=np.float32)
        frames[:, :3] = points @ rotation.T + data.geom_xpos[self._surface]
        frames[:, 3:] = quat_from_rotation_matrix(rotation)
        return frames

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose legal goals and protected targets without prescribing a motion path."""
        remaining = self._remaining_indices()
        return {"spot_frame": self._spot_frames(remaining[:1] if self.ORDERED else remaining),
                "forbidden_frame": self._spot_frames(self._forbidden_indices())}

    def evaluate_task(self) -> TaskEvaluation:
        """Award one success only when all required disks clear without any violation."""
        remaining = self._remaining_indices()
        count = len(self.SPOT_COLORS) if self.ORDERED else self.SPOT_COLORS.count("red")
        success = not remaining and not self._failure_reason
        metrics = {"target_coverage": (count - len(remaining)) / count,
                   "completed_spots": count - len(remaining), "target_spots": count,
                   "remaining_colors": [self.SPOT_COLORS[index] for index in remaining],
                   "failure_reason": self._failure_reason}
        return TaskEvaluation(float(success and not self._success_awarded), bool(success), bool(self._failure_reason),
                              metrics=metrics, language_feedback=self._failure_reason)
