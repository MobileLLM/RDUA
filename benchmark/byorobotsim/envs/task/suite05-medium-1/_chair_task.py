"""Floor placement evaluation shared by the seven bar-counter chair tasks."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from gymnasium import spaces
from scipy.spatial import ConvexHull
import trimesh

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.spatial import rotate_vec
from byorobotsim.sim.core.workspace import Workspace
from byorobotsim.sim.engines.base.runtime import PoseState
from byorobotsim.sim.gym.task import SCENARIO_SURFACE_CLEARANCE_M

from .._observations import frame_array
from ._scene import CIRCLE_RADIUS_M, CIRCLE_REGIONS, HEIGHTS, chair_start_poses, decorate_workspace


class ChairTask(RobotTaskGymnasium):
    """Require complete, simultaneous, upright, supported, stationary, released chair goals."""

    GOALS: tuple[tuple[str, str], ...] = ()
    OUTSIDE = False
    OUTSIDE_MARGIN_M = .02
    CENTER_TOLERANCE_M = .06

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Show painted targets and the exact seeded reset arrangement in previews."""
        return decorate_workspace(workspace, cls.TASK_ID, seed)

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load each stool's actual geometry and author the three floor targets."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed)
        workspace = self.preview_workspace(workspace)
        self.chair_ids = tuple(item["id"] for item in self.task_document["scenario"]["objects"])
        self.circle_positions = {color: np.asarray(workspace.region_world_pose(region)[0])
                                 for color, region in CIRCLE_REGIONS.items()}
        self._vertices = {}
        for identifier in self.chair_ids:
            source = workspace.task_objects[identifier].source
            metadata = json.loads((source.root / "asset.json").read_text())
            vertices = []
            for record in metadata["visual_meshes"]:
                mesh = trimesh.load(source.root / record["file"], force="mesh")
                axes = np.asarray([rotate_vec(record["quaternion_wxyz"], axis) for axis in np.eye(3)]).T
                vertices.append((np.asarray(mesh.vertices) * record["scale"]) @ axes.T + record["position_m"])
            self._vertices[identifier] = np.vstack(vertices) * source.scale
        self.floor_height = float(next(iter(self.circle_positions.values()))[2])
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "chair_frames": spaces.Box(-np.inf, np.inf, (len(self.chair_ids), 7), dtype=np.float32),
            "chair_heights": spaces.Box(0., np.inf, (len(self.chair_ids),), dtype=np.float32),
            "circle_frames": spaces.Box(-np.inf, np.inf, (3, 7), dtype=np.float32),
            "goal_circle_indices": spaces.Box(-1., 2., (len(self.chair_ids),), dtype=np.float32),
        })

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Reproduce the supplied seed without allowing an already-completed random start."""
        super().on_reset(options)
        starts = chair_start_poses(self.workspace, self.TASK_ID, self.np_random)
        self.initial_chair_offsets = {}
        for color, pose in starts.items():
            x, y, z = pose[0]
            self.initial_chair_offsets[color] = (x, y, z - SCENARIO_SURFACE_CLEARANCE_M)
            self.runtime.set_entity_pose(f"{color}_chair", PoseState(*pose))

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose chair identity, heights, circle order, and task-specific destination indices."""
        poses = [self.runtime.entity_pose(identifier) for identifier in self.chair_ids]
        goal_indices = {identifier: tuple(CIRCLE_REGIONS).index(color) for identifier, color in self.GOALS}
        return {
            "chair_frames": np.asarray([frame_array(pose.position, pose.quaternion) for pose in poses]),
            "chair_heights": np.asarray([HEIGHTS[identifier.removesuffix("_chair")] for identifier in self.chair_ids], dtype=np.float32),
            "circle_frames": np.asarray([frame_array(position, (1., 0., 0., 0.)) for position in self.circle_positions.values()]),
            "goal_circle_indices": np.asarray([goal_indices.get(identifier, -1) for identifier in self.chair_ids], dtype=np.float32),
        }

    def placement_metrics(self, identifier: str, circle: str | None = None) -> dict[str, Any]:
        """Check complete projected footprints, all-circle exclusion, and physical floor placement."""
        state = self.runtime.body_state(identifier)
        pose = state.pose
        values = [*pose.position, *pose.quaternion, *state.linear_velocity_m_s, *state.angular_velocity_rad_s]
        if not np.isfinite(values).all() or abs(np.linalg.norm(pose.quaternion) - 1.) > .001:
            return {"valid": False, "placed": False}
        axes = np.asarray([rotate_vec(pose.quaternion, axis) for axis in np.eye(3)]).T
        world = self._vertices[identifier] @ axes.T + pose.position
        xy = world[:, :2]
        upright = float(axes[2, 2])
        height_error = float(np.min(world[:, 2]) - self.floor_height)
        linear = float(np.linalg.norm(state.linear_velocity_m_s))
        angular = float(np.linalg.norm(state.angular_velocity_rad_s))
        supported, held, obstructed = False, False, False
        for contact in self.runtime.contacts():
            if identifier not in (contact.entity_a, contact.entity_b):
                continue
            other = contact.entity_b if contact.entity_a == identifier else contact.entity_a
            supported |= other == "floor"
            held |= other in {"robot", *self.robots}
            obstructed |= other != "floor" and other not in {"robot", *self.robots}
        # Restrict the entire chair to the room's floor; leaving the room is never an outside goal.
        floor = self.workspace.layout.ground
        floor_center = np.asarray(floor.pose[0])
        half_size = np.asarray(floor.size_m[:2]) / 2
        on_floor = bool(np.all(np.max(np.abs(xy - floor_center[:2]), axis=0) <= half_size + 1e-5))
        stable = (abs(height_error) <= .004 and upright >= math.cos(math.radians(5))
                  and linear <= .025 and angular <= .15 and supported and not held and not obstructed and on_floor)
        if circle is not None:
            target = self.circle_positions[circle][:2]
            margin = CIRCLE_RADIUS_M - float(np.max(np.linalg.norm(xy - target, axis=1)))
            center_error = float(np.linalg.norm(np.asarray(pose.position[:2]) - target))
            geometry_ok = margin >= -1e-5 and center_error <= self.CENTER_TOLERANCE_M + 1e-5
            goal_metrics = dict(target_circle=circle, footprint_margin_m=margin, center_error_m=center_error)
        else:
            hull = xy[ConvexHull(xy).vertices]
            starts, ends = hull, np.roll(hull, -1, axis=0)
            edges = ends - starts
            clearances = {}
            for color, target in self.circle_positions.items():
                relative = target[:2] - starts
                cross = edges[:, 0] * relative[:, 1] - edges[:, 1] * relative[:, 0]
                inside = bool(np.all(cross >= -1e-10))
                fractions = np.clip(np.sum(relative * edges, axis=1) / np.sum(edges * edges, axis=1), 0., 1.)
                distance = 0. if inside else float(np.min(np.linalg.norm(relative - fractions[:, None] * edges, axis=1)))
                clearances[color] = distance - CIRCLE_RADIUS_M
            geometry_ok = min(clearances.values()) >= self.OUTSIDE_MARGIN_M - 1e-5
            goal_metrics = dict(circle_clearances_m=clearances)
        return dict(valid=True, placed=bool(stable and geometry_ok), supported=bool(supported), held=bool(held),
                    obstructed=bool(obstructed), on_floor=on_floor, upright_cosine=upright,
                    height_error_m=height_error, linear_speed_m_s=linear, angular_speed_rad_s=angular, **goal_metrics)

    def evaluate_task(self) -> TaskEvaluation:
        """Reward only the complete arrangement, including unchanged chairs in a swap."""
        goals = ((identifier, None) for identifier in self.chair_ids) if self.OUTSIDE else self.GOALS
        metrics = {identifier: self.placement_metrics(identifier, circle) for identifier, circle in goals}
        invalid = any(not item["valid"] for item in metrics.values())
        success = bool(metrics) and not invalid and all(item["placed"] for item in metrics.values())
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
                              metrics=metrics, language_feedback="Invalid chair state." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report fixed color targets, requested goal assignment, and the sampled start."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID,
                "chair_ids": self.chair_ids, "circle_order_left_to_right": tuple(CIRCLE_REGIONS),
                "goal_circles": dict(self.GOALS), "outside_all_circles": self.OUTSIDE,
                "initial_chair_offsets": dict(getattr(self, "initial_chair_offsets", {}))}
