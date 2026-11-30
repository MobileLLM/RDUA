"""Shared region, contact, insertion, and stability checks for laboratory transfers."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.spatial import compose_transform, rotate_vec

from .._observations import frame_array, frame_space


class LaboratoryTransferTask(RobotTaskGymnasium):
    """Require upright, supported, released labware at the declared destination surface."""

    OBJECT_ID: str
    HEIGHT_TOLERANCE_M = .003
    UPRIGHT_TOLERANCE_RAD = math.radians(10)
    MAX_LINEAR_SPEED_M_S = .02
    MAX_ANGULAR_SPEED_RAD_S = .2
    HOLE_RADIUS_M = .015
    TUBE_RADIUS_M = .012

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Compose the source-region spawn, target surface, and complete object footprint."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        self.source_region_id = self.task_document["region_bindings"]["source_surface"]
        self.target_region_id = self.task_document["region_bindings"]["target_surface"]
        self.target_surface = workspace.regions[self.target_region_id]
        support = workspace.fixture_articulations[self.target_surface.frame.entity_id]
        # SAPIEN reports rigid one-link fixtures as actors without a link identifier.
        self._rigid_support = len(ET.parse(support.source.sapien_path).findall("link")) == 1
        for region_id in (self.source_region_id, self.target_region_id):
            region = workspace.regions[region_id]
            if region.kind != "surface" or not {"object_spawn", "object_goal"} <= set(region.allows):
                raise ValueError(f"Expected a surface allowing spawning and goals: {region_id}")
        asset = workspace.task_objects[self.OBJECT_ID].source
        metadata = json.loads((asset.root / "asset.json").read_text())
        vertices = [np.asarray(trimesh.load(asset.root / item["file"], force="mesh").vertices)
                    for item in metadata["visual_meshes"]]
        self._vertices = np.vstack(vertices) * asset.scale
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "object_pose": frame_space(), "target_surface_frame": frame_space(),
        })

    def target_surface_pose(self) -> tuple:
        """Resolve the target surface against its current supporting body or link."""
        frame = self.target_surface.frame
        pose = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
        return compose_transform(pose.position, pose.quaternion, *frame.local_pose)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the selected object's latest pose and complete destination frame."""
        pose = self.runtime.entity_pose(self.OBJECT_ID)
        target, quaternion = self.target_surface_pose()
        return {"object_pose": frame_array(pose.position, pose.quaternion),
                "target_surface_frame": frame_array(target, quaternion)}

    def placement_metrics(self) -> dict[str, float | bool]:
        """Check footprint, support height, circular insertion, tilt, motion, and release."""
        state = self.runtime.body_state(self.OBJECT_ID)
        pose = state.pose
        target, quaternion = self.target_surface_pose()
        values = np.asarray([*pose.position, *pose.quaternion, *target, *quaternion,
                             *state.linear_velocity_m_s, *state.angular_velocity_rad_s])
        if (not np.isfinite(values).all() or abs(np.linalg.norm(pose.quaternion) - 1.) > .001
                or abs(np.linalg.norm(quaternion) - 1.) > .001):
            return {"valid": False}
        object_axes = np.asarray([rotate_vec(pose.quaternion, axis) for axis in np.eye(3)]).T
        surface_axes = np.asarray([rotate_vec(quaternion, axis) for axis in np.eye(3)]).T
        local = (self._vertices @ object_axes.T + pose.position - target) @ surface_axes
        origin = (np.asarray(pose.position) - target) @ surface_axes
        axis = surface_axes.T @ object_axes[:, 2]
        margin = float(np.min(np.asarray(self.target_surface.size_m[:2]) / 2 - np.max(np.abs(local[:, :2]), axis=0)))
        if self.target_region_id.startswith("rack_slot_"):
            # The supporting surface is on the lower tray; the hole spans 59-67 mm above it.
            if axis[2] <= 0.:
                margin = -1.
            else:
                centers = [origin[:2] + (height - origin[2]) * axis[:2] / axis[2] for height in (.059, .067)]
                margin = self.HOLE_RADIUS_M - max(float(np.linalg.norm(center)) for center in centers) - self.TUBE_RADIUS_M / axis[2]
        contacts = self.runtime.contacts()
        frame = self.target_surface.frame
        supported = False
        held = False
        for contact in contacts:
            if self.OBJECT_ID not in (contact.entity_a, contact.entity_b):
                continue
            other, link = ((contact.entity_b, contact.body_b) if contact.entity_a == self.OBJECT_ID
                           else (contact.entity_a, contact.body_a))
            supported |= other == frame.entity_id and (frame.link_id is None or link == frame.link_id
                                                       or (link is None and self._rigid_support))
            held |= other in {"robot", *self.robots}
        return {"valid": True, "footprint_margin_m": float(margin), "height_error_m": float(np.min(local[:, 2])),
                "upright_cosine": float(axis[2]), "linear_speed_m_s": float(np.linalg.norm(state.linear_velocity_m_s)),
                "angular_speed_rad_s": float(np.linalg.norm(state.angular_velocity_rad_s)),
                "supported": supported, "held": held}

    def evaluate_task(self) -> TaskEvaluation:
        """Succeed only after labware rests upright at the goal and the robot releases it."""
        metrics = self.placement_metrics()
        invalid = not metrics["valid"]
        success = (not invalid and metrics["footprint_margin_m"] >= -1e-5
                   and abs(metrics["height_error_m"]) <= self.HEIGHT_TOLERANCE_M
                   and metrics["upright_cosine"] >= math.cos(self.UPRIGHT_TOLERANCE_RAD)
                   and metrics["linear_speed_m_s"] <= self.MAX_LINEAR_SPEED_M_S
                   and metrics["angular_speed_rad_s"] <= self.MAX_ANGULAR_SPEED_RAD_S
                   and metrics["supported"] and not metrics["held"])
        return TaskEvaluation(reward=float(success and not self._success_awarded), success=bool(success), failure=invalid,
                              metrics=metrics, language_feedback="Invalid labware pose or velocity." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report source and target regions alongside physical placement diagnostics."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID, "object_id": self.OBJECT_ID,
                "source_region": self.source_region_id, "target_region": self.target_region_id,
                **self.placement_metrics()}
