"""Shared physical placement evaluation for the three colored shelf cans."""

from __future__ import annotations

from dataclasses import replace
import json
import math
import inspect
from pathlib import Path
from typing import Any, Mapping

import numpy as np
import trimesh

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.spatial import compose_transform, rotate_vec
from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace import Workspace
from byorobotsim.sim.gym.task import compose_task_workspace

from .._observations import frame_array, frame_space


class CanTask(RobotTaskGymnasium):
    """Share portable can loading, surface geometry, and physical placement checks."""

    CAN_IDS = ("red_can", "blue_can", "green_can")
    ADAPT_CORNERS = True
    HEIGHT_TOLERANCE_M = .003
    UPRIGHT_TOLERANCE_RAD = math.radians(10)
    MAX_LINEAR_SPEED_M_S = .02
    MAX_ANGULAR_SPEED_RAD_S = .2

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Preserve each authored can's corner and edge clearance on resized shelves."""
        if not cls.ADAPT_CORNERS or all(np.allclose(region.size_m[:2], [.32, 1.48]) for region in workspace.regions.values()):
            return workspace
        task_path = Path(inspect.getfile(cls)).with_name(f"{cls.TASK_ID}.yaml")
        task = load_validated_document(task_path, schema_name="task.schema.yaml")
        for item in task["scenario"]["objects"]:
            placement = item["placement"]
            size = workspace.regions[placement["region"]].size_m
            offset = placement["offset_m"]
            for axis, baseline_size in enumerate((.32, 1.48)):
                # Fixed distances from the edges preserve the saved corner and seeded jitter.
                offset[axis] -= math.copysign((baseline_size - size[axis]) / 2, offset[axis])
        return compose_task_workspace(replace(workspace, task_objects={}), task, task_path)

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load all three reset cans and their complete visual footprints."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        workspace = self.preview_workspace(workspace)
        if set(workspace.task_objects) != set(self.CAN_IDS):
            raise ValueError("Each shelf task requires one red, one blue, and one green can")
        self.source_regions = {item["id"]: item["placement"]["region"]
                               for item in self.task_document["scenario"]["objects"]}
        self.source_offsets = {}
        self._vertices = {}
        for identifier, region_id in self.source_regions.items():
            region = workspace.regions[region_id]
            if region.kind != "surface" or not {"object_spawn", "object_goal"} <= set(region.allows):
                raise ValueError(f"Expected a surface allowing can spawning and goals: {region_id}")
            target, quaternion = workspace.region_world_pose(region_id)
            axes = np.asarray([rotate_vec(quaternion, axis) for axis in np.eye(3)]).T
            offset = (np.asarray(workspace.task_objects[identifier].root_pose[0]) - target) @ axes
            self.source_offsets[identifier] = (float(offset[0]), float(offset[1]), 0.)
            asset = workspace.task_objects[identifier].source
            metadata = json.loads((asset.root / "asset.json").read_text())
            vertices = []
            for item in metadata["visual_meshes"]:
                mesh = trimesh.load(asset.root / item["file"], force="mesh")
                axes = np.asarray([rotate_vec(item["quaternion_wxyz"], axis) for axis in np.eye(3)]).T
                vertices.append((np.asarray(mesh.vertices) * item["scale"]) @ axes.T + item["position_m"])
            self._vertices[identifier] = np.vstack(vertices) * asset.scale
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)

    def surface_pose(self, region_id: str, offset: tuple = (0., 0., 0.)) -> tuple:
        """Resolve a region-local goal against the live supporting counter or shelf."""
        frame = self.workspace.regions[region_id].frame
        pose = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
        return compose_transform(*compose_transform(pose.position, pose.quaternion, *frame.local_pose),
                                 offset, (1., 0., 0., 0.))

    def placement_metrics(
        self, identifier: str, region_id: str, *, offset: tuple = (0., 0., 0.),
        radius: float | None = None, size_m: tuple[float, float] | None = None,
    ) -> dict[str, float | bool]:
        """Check the whole can inside its shelf and optional marked circle or slot."""
        state = self.runtime.body_state(identifier)
        pose = state.pose
        target, quaternion = self.surface_pose(region_id, offset)
        values = np.asarray([*pose.position, *pose.quaternion, *target, *quaternion,
                             *state.linear_velocity_m_s, *state.angular_velocity_rad_s])
        if (not np.isfinite(values).all() or abs(np.linalg.norm(pose.quaternion) - 1.) > .001
                or abs(np.linalg.norm(quaternion) - 1.) > .001):
            return {"valid": False, "placed": False}
        object_axes = np.asarray([rotate_vec(pose.quaternion, axis) for axis in np.eye(3)]).T
        surface_axes = np.asarray([rotate_vec(quaternion, axis) for axis in np.eye(3)]).T
        local = (self._vertices[identifier] @ object_axes.T + pose.position - target) @ surface_axes
        region = self.workspace.regions[region_id]
        surface_local = local[:, :2] + np.asarray(offset[:2])
        margin = float(np.min(np.asarray(region.size_m[:2]) / 2 - np.max(np.abs(surface_local), axis=0)))
        if radius is not None:
            margin = min(margin, radius - float(np.max(np.linalg.norm(local[:, :2], axis=1))))
        if size_m is not None:
            margin = min(margin, float(np.min(np.asarray(size_m) / 2 - np.max(np.abs(local[:, :2]), axis=0))))
        supported, held = False, False
        frame = region.frame
        robot_entities = {"robot", *self.robots}
        for contact in self.runtime.contacts():
            if identifier not in (contact.entity_a, contact.entity_b):
                continue
            other, link = ((contact.entity_b, contact.body_b) if contact.entity_a == identifier
                           else (contact.entity_a, contact.body_a))
            # All six supports are rigid one-link assets; SAPIEN identifies them as actors.
            supported |= other == frame.entity_id and link in (None, frame.link_id)
            held |= other in robot_entities
        metrics = {"valid": True, "footprint_margin_m": margin,
                "height_error_m": float(np.min(local[:, 2])),
                "upright_cosine": float(np.dot(surface_axes[:, 2], object_axes[:, 2])),
                "linear_speed_m_s": float(np.linalg.norm(state.linear_velocity_m_s)),
                "angular_speed_rad_s": float(np.linalg.norm(state.angular_velocity_rad_s)),
                "supported": bool(supported), "held": bool(held)}
        metrics["placed"] = bool(margin >= -1e-5 and abs(metrics["height_error_m"]) <= self.HEIGHT_TOLERANCE_M
                                 and metrics["upright_cosine"] >= math.cos(self.UPRIGHT_TOLERANCE_RAD)
                                 and metrics["linear_speed_m_s"] <= self.MAX_LINEAR_SPEED_M_S
                                 and metrics["angular_speed_rad_s"] <= self.MAX_ANGULAR_SPEED_RAD_S
                                 and supported and not held)
        return metrics


class CanTransferTask(CanTask):
    """Place the named can upright and released anywhere inside its goal shelf."""

    OBJECT_ID: str

    def __init__(self, **kwargs: Any) -> None:
        """Bind the selected can and preserve the original transfer observations."""
        super().__init__(**kwargs)
        self.source_region_id = self.task_document["region_bindings"]["source_surface"]
        self.target_region_id = self.task_document["region_bindings"]["target_surface"]
        self.target_surface = self.workspace.regions[self.target_region_id]
        if self.target_surface.kind != "surface" or "object_goal" not in self.target_surface.allows:
            raise ValueError(f"Expected a can goal surface: {self.target_region_id}")
        self.extend_observation_space({"object_frame": frame_space(), "target_surface_frame": frame_space()})

    def target_surface_pose(self) -> tuple:
        """Return the original transfer destination's live world frame."""
        return self.surface_pose(self.target_region_id)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the selected can and destination in the existing pose format."""
        pose = self.runtime.entity_pose(self.OBJECT_ID)
        return {"object_frame": frame_array(pose.position, pose.quaternion),
                "target_surface_frame": frame_array(*self.target_surface_pose())}

    def placement_metrics(self) -> dict[str, float | bool]:
        """Measure the selected can against the original whole-shelf goal."""
        return super().placement_metrics(self.OBJECT_ID, self.target_region_id)

    def evaluate_task(self) -> TaskEvaluation:
        """Award one sparse success when the correct can rests inside its goal region."""
        metrics = self.placement_metrics()
        invalid = not metrics["valid"]
        success = metrics["placed"]
        return TaskEvaluation(reward=float(success and not self._success_awarded), success=bool(success), failure=invalid,
                              metrics=metrics, language_feedback="Invalid can pose or velocity." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report the named can, source and target regions, and physical diagnostics."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID, "object_id": self.OBJECT_ID,
                "source_region": self.source_region_id, "target_region": self.target_region_id,
                **self.placement_metrics()}
