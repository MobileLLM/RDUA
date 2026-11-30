"""Contact-only wiping on the upper face of the slanted counter plate."""

from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.spatial import compose_transform, quat_from_rotation_matrix
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody, WorkspaceFrame
from byorobotsim.tool_data import TOOL_ROOT

from .._observations import frame_space


class WipingTask(RobotTaskGymnasium):
    """Track rigid-pad coverage without force, velocity, or dwell thresholds (MuJoCo)."""

    COLOR: str | None = None
    COLORS = {"red": (0.9, 0.025, 0.025, 1.), "blue": (0.025, 0.1, 0.95, 1.),
              "black": (0.015, 0.015, 0.015, 1.)}
    COLOR_SEEDS = {"red": 0, "blue": 1, "black": 2}
    PAD_DIAMETER_M = float(json.loads((TOOL_ROOT / "polish_pad/manifest.json").read_text())["contact"]["diameter_m"])
    MAX_SPOT_DIAMETER_M = PAD_DIAMETER_M - .02
    SPOT_DIAMETER_RANGES_M = {"red": (.02, .03), "blue": (.04, .05),
                              "black": (.065, MAX_SPOT_DIAMETER_M)}
    CELL_M = .005

    @classmethod
    def surface_half_size(cls, half: np.ndarray) -> np.ndarray:
        """Return the surface-local half extents of the tracked wiping rectangle."""
        return half.copy()

    @classmethod
    def surface_cell_half_size(cls, half: np.ndarray) -> np.ndarray:
        """Return exact cell half widths after fitting a complete grid to the rectangle."""
        target_half = cls.surface_half_size(half)
        counts = cls.surface_cell_counts(half)
        return target_half[:2] / counts

    @classmethod
    def surface_cell_counts(cls, half: np.ndarray) -> np.ndarray:
        """Return the number of complete cells along each surface axis."""
        return np.ceil(2 * cls.surface_half_size(half)[:2] / cls.CELL_M).astype(int)

    @classmethod
    def surface_samples(cls, half: np.ndarray) -> np.ndarray:
        """Return cell centers spanning the task's surface-local wiping target."""
        nx, ny = cls.surface_cell_counts(half)
        half = cls.surface_half_size(half)
        x = -half[0] + (np.arange(nx) + .5) * 2 * half[0] / nx
        y = -half[1] + (np.arange(ny) + .5) * 2 * half[1] / ny
        xx, yy = np.meshgrid(x, y, indexing="ij")
        return np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, half[2])))

    @classmethod
    def _sample_spot(cls, half: np.ndarray, rng: np.random.Generator) -> np.ndarray:
        """Sample a contained spot with a distinct size range and random stream per color."""
        entropy = int(rng.integers(0, 2**32))
        spot_rng = np.random.default_rng(np.random.SeedSequence([entropy, cls.COLOR_SEEDS[cls.COLOR]]))
        diameter_range = cls.SPOT_DIAMETER_RANGES_M[cls.COLOR]
        radius = float(spot_rng.uniform(*diameter_range)) / 2
        uv = spot_rng.uniform(-half[:2] + radius, half[:2] - radius)
        return np.array([*uv, radius])

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Add a non-colliding spot matching a seeded reset to static task previews."""
        if cls.COLOR is None:
            return workspace
        half = np.asarray(workspace.fixtures["slanted_surface"].size_m) / 2
        u, v, radius = cls._sample_spot(half, np.random.default_rng(seed))
        pose = compose_transform(
            *workspace.frame_world_pose(WorkspaceFrame("slanted_surface")),
            (float(u), float(v), float(half[2] + .0002)), (1., 0., 0., 0.),
        )
        marker = WorkspaceBody("wipe_spot", visuals=(GeometrySpec(
            "spot", "cylinder", (float(radius), .0001), transform=pose, rgba=cls.COLORS[cls.COLOR],
        ),))
        return replace(workspace, fixtures={**workspace.fixtures, marker.id: marker})

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Compose the existing robot and plate, adding a non-colliding spot visual."""
        if engine != "mujoco":
            raise ValueError("Counter wiping currently supports the MuJoCo engine only")
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        if self.COLOR is not None:
            marker = WorkspaceBody("wipe_spot", visuals=(GeometrySpec(
                "spot", "cylinder", (.04, .0001), rgba=self.COLORS[self.COLOR],
            ),))
            workspace = replace(workspace, fixtures={**workspace.fixtures, marker.id: marker})
        else:
            workspace = self.preview_workspace(workspace)
        super().__init__(robots, workspace, mounts=mounts, engine=engine,
                         sim_config=sim_config, gym_config=gym_config, initial_pose=initial_pose)
        model = self.runtime.model
        surface_body = self.runtime.workspace_body_ids["slanted_surface"]
        surface_geoms = [i for i in range(model.ngeom) if model.geom_bodyid[i] == surface_body
                         and model.geom_contype[i] != 0]
        if len(surface_geoms) != 1:
            self.close()
            raise ValueError("Expected one box collision for slanted_surface")
        self._surface = surface_geoms[0]
        self._pads = [i for i in range(model.ngeom)
                      if model.geom(i).name.endswith("__pad_collision_0")]
        if not self._pads:
            self.close()
            raise ValueError("Wiping requires the bundled rigid polish_pad tool")
        self._marker = next((i for i in range(model.ngeom)
                             if model.geom(i).name.endswith("/wipe_spot/geom/spot")), None)
        half = model.geom_size[self._surface].copy()
        self._half = half
        self._points = self.surface_samples(half)
        cell_half = self.surface_cell_half_size(half)
        corners = np.array([[u, v, 0.] for u in (-cell_half[0], cell_half[0])
                            for v in (-cell_half[1], cell_half[1])])
        self._cell_corners = self._points[:, None, :] + corners
        self._wiped = np.zeros(len(self._points), dtype=bool)
        self._target = np.ones(len(self._points), dtype=bool)
        self._spot = np.zeros(3)
        self._spot_cleared = False
        self._failure_reason = ""
        self.extend_observation_space({"spot_frame": spaces.Sequence(frame_space(), stack=True)})

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear coverage and sample exactly one contained spot using Gym's seeded RNG."""
        super().on_reset(options)
        self._wiped[:] = False
        self._target[:] = True
        self._spot[:] = 0.
        self._spot_cleared = False
        self._failure_reason = ""
        if self.COLOR is not None:
            self._spot[:] = self._sample_spot(self._half, self.np_random)
            uv, radius = self._spot[:2], self._spot[2]
            self._target = np.linalg.norm(self._points[:, :2] - uv, axis=1) <= radius
            model, data = self.runtime.model, self.runtime.data
            rotation = data.geom_xmat[self._surface].reshape(3, 3)
            position = data.geom_xpos[self._surface] + rotation @ np.array([*uv, self._half[2] + .0002])
            # This world-fixed visual has no contacts and never changes the plate physics.
            # Disable the compiler's identity-transform shortcut before moving the visual.
            model.geom_sameframe[self._marker] = 0
            model.geom_pos[self._marker] = position
            # Use the live surface body's world quaternion, including rigid parents.
            model.geom_quat[self._marker] = data.xquat[int(model.geom_bodyid[self._surface])]
            model.geom_size[self._marker, :2] = (radius, .0001)
            model.geom_rgba[self._marker] = self.COLORS[self.COLOR]
            data.geom_xpos[self._marker] = position
            data.geom_xmat[self._marker] = rotation.ravel()

    def _surface_contacts(self) -> list[tuple[int, np.ndarray]]:
        """Return robot and pad contacts on the plate's upper face in surface coordinates."""
        model, data = self.runtime.model, self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        origin = data.geom_xpos[self._surface]
        contacts = []
        for contact in data.contact:
            a, b = map(int, contact.geom)
            other = b if a == self._surface else a if b == self._surface else -1
            if other < 0 or contact.dist > 0:
                continue
            if other not in self._pads and not model.geom(other).name.startswith("robot/"):
                continue
            local = (contact.pos - origin) @ rotation
            if abs(local[2] - self._half[2]) <= .002 and np.all(abs(local[:2]) <= self._half[:2] + .001):
                contacts.append((other, local))
        return contacts

    def _pad_footprint(self, pad: int) -> np.ndarray:
        """Intersect a contacting pad cylinder with the face, with 1 mm axial compliance."""
        model, data = self.runtime.model, self.runtime.data
        surface_rotation = data.geom_xmat[self._surface].reshape(3, 3)
        pad_rotation = data.geom_xmat[pad].reshape(3, 3)
        basis = surface_rotation[:, :2].T @ pad_rotation
        origin = data.geom_xpos[self._surface] + surface_rotation[:, 2] * self._half[2]
        offset = (origin - data.geom_xpos[pad]) @ pad_rotation
        radius, height = model.geom_size[pad, :2]
        def clip(vertices: np.ndarray, normal: np.ndarray, limit: float) -> np.ndarray:
            """Clip a convex polygon against one closed half-plane."""
            if not len(vertices):
                return vertices
            distance = vertices @ normal - limit
            inside = distance <= 0
            crossing = np.roll(inside, 1) != inside
            previous_distance = np.roll(distance, 1)
            ratio = np.divide(previous_distance, previous_distance - distance,
                              out=np.zeros(len(vertices)), where=crossing)
            previous = np.roll(vertices, 1, axis=0)
            result = np.empty((2 * len(vertices), 2))
            result[::2] = previous + ratio[:, None] * (vertices - previous)
            result[1::2] = vertices
            return result[np.column_stack((crossing, inside)).ravel()]

        # Circumscribed facets conservatively include the entire round pad; excess is < 0.02 mm.
        normal = surface_rotation[:, 2] @ pad_rotation
        if abs(normal[2]) > .05:
            # Parameterize the elliptical side-wall intersection, then clip the cylinder ends.
            angles = (np.arange(128) + .5) * (2 * np.pi / 128)
            rim = radius / np.cos(np.pi / 128) * np.column_stack((np.cos(angles), np.sin(angles)))
            height_on_plane = (offset @ normal - rim @ normal[:2]) / normal[2]
            polygon = (np.column_stack((rim, height_on_plane)) - offset) @ basis.T
            if normal[2] < 0:
                polygon = polygon[::-1]
        else:
            # Near-parallel axes need bounded half-plane clipping instead of a huge ellipse.
            polygon = np.array([[-self._half[0], -self._half[1]], [self._half[0], -self._half[1]],
                                [self._half[0], self._half[1]], [-self._half[0], self._half[1]]])
            for angle in np.arange(128) * (2 * np.pi / 128):
                direction = np.array([np.cos(angle), np.sin(angle)])
                polygon = clip(polygon, basis[:, :2] @ direction, float(radius - offset[:2] @ direction))
                if not len(polygon):
                    return polygon
        polygon = clip(polygon, basis[:, 2], float(height + .001 - offset[2]))
        polygon = clip(polygon, -basis[:, 2], float(height + .001 + offset[2]))
        for axis in range(2):
            direction = np.eye(2)[axis]
            polygon = clip(polygon, direction, float(self._half[axis]))
            polygon = clip(polygon, -direction, float(self._half[axis]))
        return polygon

    @staticmethod
    def _disk_inside_cylinder(center: np.ndarray, radius: float, normal: np.ndarray,
                              cylinder_radius: float, half_height: float) -> bool:
        """Check the whole tilted disk against a cylinder, including axial compliance."""
        axial_radius = radius * float(np.linalg.norm(normal[:2]))
        if abs(center[2]) + axial_radius > half_height + .001:
            return False
        distance = float(np.linalg.norm(center[:2]))
        if distance + radius <= cylinder_radius:
            return True
        cosine = min(1., abs(float(normal[2])))
        if distance + radius * cosine > cylinder_radius:
            return False

        # Projection into the cylinder's radial plane produces an ellipse with
        # semiaxes radius*cosine and radius. Find its farthest point, rather
        # than using the enclosing circle that rejects valid tilted contacts.
        tilt = float(np.linalg.norm(normal[:2]))
        if tilt < 1e-12 or radius <= 0.:
            return distance <= cylinder_radius
        direction = normal[:2] / tilt
        along = abs(float(center[:2] @ direction))
        across = abs(float(center[0] * direction[1] - center[1] * direction[0]))
        p, s = cosine * along / radius, across / radius
        gap = max(0., 1. - cosine * cosine)
        if s <= 1e-15:
            u = min(1., p / gap) if gap > 0. else 1.
            v = math.sqrt(max(0., 1. - u * u))
        else:
            # The maximizing unit vector has components p/(gap+t), s/t.
            # Their squared norm decreases monotonically for t > 0.
            lower, upper = 0., math.hypot(p, s)
            for _ in range(48):
                middle = (lower + upper) / 2
                if math.hypot(p / (gap + middle), s / middle) > 1.:
                    lower = middle
                else:
                    upper = middle
            u, v = p / (gap + upper), s / upper
            length = math.hypot(u, v)
            u, v = u / length, v / length
        farthest = math.hypot(along + radius * cosine * u, across + radius * v)
        return farthest <= cylinder_radius + 1e-12

    def _sample_contact(self) -> None:
        """Clear only whole cells or a whole circular spot covered by a contacting pad."""
        model, data = self.runtime.model, self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        origin = data.geom_xpos[self._surface]
        active = {other for other, _ in self._surface_contacts() if other in self._pads}
        if active:
            corners_world = self._cell_corners @ rotation.T + origin
            for pad in active:
                pad_rotation = data.geom_xmat[pad].reshape(3, 3)
                local = (corners_world - data.geom_xpos[pad]) @ pad_rotation
                radius, half_height = model.geom_size[pad, :2]
                # A square lies inside the convex pad cylinder iff all its corners do.
                covered = ((np.linalg.norm(local[..., :2], axis=-1) <= radius)
                           & (abs(local[..., 2]) <= half_height + .001))
                self._wiped |= np.all(covered, axis=1)
                if self.COLOR is not None:
                    center = origin + rotation @ np.array([*self._spot[:2], self._half[2]])
                    local_center = (center - data.geom_xpos[pad]) @ pad_rotation
                    normal = rotation[:, 2] @ pad_rotation
                    if self._disk_inside_cylinder(local_center, self._spot[2], normal, radius, half_height):
                        self._spot_cleared = True
                        self._wiped[self._target] = True
        if self.COLOR is not None and self._spot_cleared:
            self.runtime.model.geom_rgba[self._marker, 3] = 0.

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Sample contact each physics tick while preserving position-control Gym behavior."""
        if self._mount_constraint_failed:
            return super().step(action)
        bounded = self._validated_action(action)
        targets = self.action_to_targets(bounded)
        self.before_step(bounded, targets)
        self.runtime.set_targets(targets)
        self._sample_contact()
        for _ in range(self._physics_steps_per_action):
            if self._failure_reason:
                break
            self.runtime.step(1)
            self._sample_contact()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded))
        limit = self.gym_config.max_episode_time_sec
        truncated = bool((limit is not None and self.runtime.time >= limit - 1e-9)
                         or self.is_truncated(observation))
        return observation, reward, self.is_terminated(observation), truncated, self._info(observation, action=bounded)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Return uncleared target centers with +Z pointing out of the wiping surface."""
        if self.COLOR is None:
            points = self._points[self._target & ~self._wiped]
        else:
            points = (np.empty((0, 3)) if self._spot_cleared else
                      np.array([[*self._spot[:2], self._half[2]]]))
        data = self.runtime.data
        rotation = data.geom_xmat[self._surface].reshape(3, 3)
        frames = np.empty((len(points), 7), dtype=np.float32)
        frames[:, :3] = points @ rotation.T + data.geom_xpos[self._surface]
        frames[:, 3:] = quat_from_rotation_matrix(rotation)
        return {"spot_frame": frames}

    def evaluate_task(self) -> TaskEvaluation:
        """Require complete coverage of every square cell or the complete colored spot."""
        success = bool(np.all(self._wiped[self._target]) if self.COLOR is None else self._spot_cleared)
        success = success and not self._failure_reason
        return TaskEvaluation(float(success and not self._success_awarded), bool(success), bool(self._failure_reason),
                              metrics={"surface_coverage": float(np.mean(self._wiped)),
                                       "target_coverage": float(np.mean(self._wiped[self._target])),
                                       "failure_reason": self._failure_reason},
                              language_feedback=self._failure_reason)
