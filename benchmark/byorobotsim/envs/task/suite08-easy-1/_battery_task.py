"""Shared battery seating, moving-slot, contact, and seeded rack-placement behavior."""

from __future__ import annotations

from dataclasses import replace
import json
import math
from pathlib import Path
from typing import Any, Mapping

import numpy as np
from gymnasium import spaces
import trimesh

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.spatial import compose_transform, rotate_vec
from byorobotsim.sim.core.workspace import Workspace
from byorobotsim.sim.engines.base.runtime import PoseState
from byorobotsim.sim.gym.task import SCENARIO_SURFACE_CLEARANCE_M

from .._observations import frame_array


def sample_rack_placements(rng: np.random.Generator) -> list[tuple[str, list[float]]]:
    """Sample three upright cells on arbitrary rack levels with 20 mm edge and pair clearance."""
    placements = []
    for _ in range(3):
        for _ in range(1000):
            region = f"rack_level{int(rng.integers(1, 5)):02d}"
            xy = rng.uniform([-.19, -.235], [.19, .235])
            if all(other != region or np.linalg.norm(xy - offset[:2]) >= .100 for other, offset in placements):
                placements.append((region, [float(xy[0]), float(xy[1]), 0.]))
                break
        else:
            raise RuntimeError("Could not place three separated rack batteries")
    return placements


class BatteryTask(RobotTaskGymnasium):
    """Require every requested cell upright, supported, stable, and released at its goal."""

    GOALS: tuple[tuple[str, str], ...]
    PRESERVE_IDS: tuple[str, ...] = ()
    RANDOMIZE_RACK = False

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Match seeded runtime rack randomization in the catalogue and scene browser."""
        if not cls.RANDOMIZE_RACK:
            return workspace
        objects = dict(workspace.task_objects)
        for identifier, (region, offset) in zip(("red_battery", "green_battery", "blue_battery"),
                                                sample_rack_placements(np.random.default_rng(seed))):
            offset[2] += SCENARIO_SURFACE_CLEARANCE_M
            objects[identifier] = replace(objects[identifier], root_pose=workspace.region_world_pose(region, tuple(offset)))
        return replace(workspace, task_objects=objects)

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load exact mesh footprints, goal regions, and occupied slots from the scenario."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        workspace = self.preview_workspace(workspace, seed=0)
        self.battery_ids = tuple(item["id"] for item in self.task_document["scenario"]["objects"])
        self.goal_regions = tuple((identifier, self.task_document["region_bindings"][binding]) for identifier, binding in self.GOALS)
        self.preserved_regions = tuple((item["id"], item["placement"]["region"])
            for item in self.task_document["scenario"]["objects"] if item["id"] in self.PRESERVE_IDS)
        self._vertices = {}
        for identifier in self.battery_ids:
            asset = workspace.task_objects[identifier].source
            metadata = json.loads((asset.root / "asset.json").read_text())
            vertices = []
            for record in metadata["visual_meshes"]:
                mesh = trimesh.load(asset.root / record["file"], force="mesh")
                axes = np.asarray([rotate_vec(record["quaternion_wxyz"], axis) for axis in np.eye(3)]).T
                vertices.append((np.asarray(mesh.vertices) * record["scale"]) @ axes.T + record["position_m"])
            self._vertices[identifier] = np.vstack(vertices) * asset.scale
        source = workspace.fixture_articulations["machine"].source
        cabinet_metadata = json.loads((source.root / "asset.json").read_text())
        self.pocket_radius = cabinet_metadata["pocket_diameter_m"] * source.scale / 2
        for _, region_id in (*self.goal_regions, *self.preserved_regions):
            region = workspace.regions[region_id]
            if region.kind != "surface" or "object_goal" not in region.allows:
                raise ValueError(f"Expected a physical battery goal surface: {region_id}")
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "battery_frames": spaces.Box(-np.inf, np.inf, (len(self.battery_ids), 7), dtype=np.float32),
            "target_frames": spaces.Box(-np.inf, np.inf, (len(self.goal_regions), 7), dtype=np.float32),
        })

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Restore occupied slots and resample the three rack distractors reproducibly."""
        super().on_reset(options)
        self.rack_sources = {}
        if self.RANDOMIZE_RACK:
            for identifier, (region, offset) in zip(("red_battery", "green_battery", "blue_battery"),
                                                    sample_rack_placements(self.np_random)):
                offset[2] += SCENARIO_SURFACE_CLEARANCE_M
                self.runtime.set_entity_pose(identifier, PoseState(*self.workspace.region_world_pose(region, tuple(offset))))
                self.rack_sources[identifier] = region

    def target_pose(self, region_id: str, offset: tuple = (0., 0., 0.)) -> tuple:
        """Resolve a goal against its current rack or moving drawer-link pose."""
        frame = self.workspace.regions[region_id].frame
        pose = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
        return compose_transform(*compose_transform(pose.position, pose.quaternion, *frame.local_pose), offset, (1., 0., 0., 0.))

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose scenario-order battery poses and live goal frames in goal order."""
        poses = [self.runtime.entity_pose(identifier) for identifier in self.battery_ids]
        return {"battery_frames": np.asarray([frame_array(pose.position, pose.quaternion) for pose in poses]),
                "target_frames": np.asarray([frame_array(*self.target_pose(region)) for _, region in self.goal_regions])}

    def placement_metrics(
        self, identifier: str, region_id: str, *, offset: tuple = (0., 0., 0.), radius: float | None = None,
    ) -> dict[str, float | bool]:
        """Check actual visual containment, circular pocket fit, correct-link contact, and release."""
        state = self.runtime.body_state(identifier)
        target, quaternion = self.target_pose(region_id, offset)
        pose = state.pose
        values = [*pose.position, *pose.quaternion, *target, *quaternion,
                  *state.linear_velocity_m_s, *state.angular_velocity_rad_s]
        if (not np.isfinite(values).all() or abs(np.linalg.norm(pose.quaternion) - 1.) > .001
                or abs(np.linalg.norm(quaternion) - 1.) > .001):
            return {"valid": False, "placed": False}
        axes = np.asarray([rotate_vec(quaternion, axis) for axis in np.eye(3)]).T
        object_axes = np.asarray([rotate_vec(pose.quaternion, axis) for axis in np.eye(3)]).T
        local = (self._vertices[identifier] @ object_axes.T + pose.position - target) @ axes
        region = self.workspace.regions[region_id]
        if "_slot_" in region_id:
            radius = self.pocket_radius
        margin = (radius - float(np.max(np.linalg.norm(local[:, :2], axis=1))) if radius is not None else
                  float(np.min(np.asarray(region.size_m[:2]) / 2 - np.max(np.abs(local[:, :2]), axis=0))))
        supported, held = False, False
        for contact in self.runtime.contacts():
            if identifier not in (contact.entity_a, contact.entity_b):
                continue
            other, link = ((contact.entity_b, contact.body_b) if contact.entity_a == identifier
                           else (contact.entity_a, contact.body_a))
            supported |= other == region.frame.entity_id and (link == region.frame.link_id
                          or (region.frame.entity_id == "rack" and link is None))
            held |= other in {"robot", *self.robots}
        height, upright = float(np.min(local[:, 2])), float(np.dot(axes[:, 2], object_axes[:, 2]))
        linear, angular = float(np.linalg.norm(state.linear_velocity_m_s)), float(np.linalg.norm(state.angular_velocity_rad_s))
        placed = (margin >= -1e-5 and abs(height) <= .003 and upright >= math.cos(math.radians(5))
                  and linear <= .02 and angular <= .2 and supported and not held)
        return dict(valid=True, placed=bool(placed), footprint_margin_m=margin, height_error_m=height,
                    upright_cosine=upright, linear_speed_m_s=linear, angular_speed_rad_s=angular,
                    supported=bool(supported), held=bool(held))

    def evaluate_task(self) -> TaskEvaluation:
        """Require simultaneous goal placements and preservation of preoccupied drawer slots."""
        metrics = {identifier: self.placement_metrics(identifier, region) for identifier, region
                   in (*self.goal_regions, *self.preserved_regions)}
        invalid = any(not item["valid"] for item in metrics.values())
        success = not invalid and all(item["placed"] for item in metrics.values())
        return TaskEvaluation(float(success and not self._success_awarded), success, failure=invalid,
                              metrics=metrics, language_feedback="Invalid battery state." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Expose live randomized source levels and the exact drawer and rack goals."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID,
                "goal_regions": dict(self.goal_regions), "rack_sources": dict(getattr(self, "rack_sources", {}))}
