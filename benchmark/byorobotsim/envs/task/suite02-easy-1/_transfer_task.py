"""Shared scene composition and surface-containment evaluation for box transfers."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Mapping

import numpy as np
import trimesh

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.spatial import compose_transform, rotate_vec

from .._observations import frame_array, frame_space


class BoxTransferTask(RobotTaskGymnasium):
    """Move one rounded cube into a declared destination surface with a sparse reward."""

    OBJECT_ID = "box"
    SURFACE_HEIGHT_TOLERANCE_M = 0.005
    NUMERIC_TOLERANCE_M = 1e-6

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Load this task's exact reset pose, shared cube asset, and destination region."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        bindings = self.task_document["region_bindings"]
        self.source_region_id = bindings["source_surface"]
        self.target_region_id = bindings["target_surface"]
        self.target_surface = workspace.regions[self.target_region_id]
        if self.target_surface.kind != "surface" or "object_goal" not in self.target_surface.allows:
            raise ValueError("The transfer destination must allow object goals on a surface")
        item = workspace.task_objects[self.OBJECT_ID]
        mesh = trimesh.load(item.source.root / "meshes/visual/rounded_metal_cube.obj", force="mesh")
        self._cube_vertices = np.asarray(mesh.vertices) * item.source.scale
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        self.extend_observation_space({
            "box_frame": frame_space(), "target_surface_frame": frame_space(),
        })

    def target_surface_pose(self) -> tuple:
        """Resolve the destination frame from its live supporting fixture pose."""
        frame = self.target_surface.frame
        parent = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
        return compose_transform(parent.position, parent.quaternion, *frame.local_pose)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose the workpiece and destination poses as optional privileged state."""
        box = self.runtime.entity_pose(self.OBJECT_ID)
        position, quaternion = self.target_surface_pose()
        return {"box_frame": frame_array(box.position, box.quaternion),
                "target_surface_frame": frame_array(position, quaternion)}

    def _placement_metrics(self) -> dict[str, float]:
        """Measure the complete rotated mesh footprint and its height above the goal."""
        box = self.runtime.entity_pose(self.OBJECT_ID)
        surface_position, surface_quaternion = self.target_surface_pose()
        poses = np.asarray([*box.position, *box.quaternion, *surface_position, *surface_quaternion])
        if (not np.isfinite(poses).all() or np.linalg.norm(box.quaternion) < 1e-8
                or np.linalg.norm(surface_quaternion) < 1e-8):
            return {"footprint_margin_m": float("nan"), "surface_height_error_m": float("nan")}
        box_axes = np.asarray([rotate_vec(box.quaternion, axis) for axis in np.eye(3)]).T
        surface_axes = np.asarray([rotate_vec(surface_quaternion, axis) for axis in np.eye(3)]).T
        world_vertices = self._cube_vertices @ box_axes.T + box.position
        local_vertices = (world_vertices - surface_position) @ surface_axes
        margins = np.asarray(self.target_surface.size_m[:2]) / 2 - np.max(np.abs(local_vertices[:, :2]), axis=0)
        return {"footprint_margin_m": float(np.min(margins)),
                "surface_height_error_m": float(np.min(local_vertices[:, 2]))}

    def evaluate_task(self) -> TaskEvaluation:
        """Succeed when the cube fits within the target surface at its support height."""
        metrics = self._placement_metrics()
        invalid = not all(np.isfinite(value) for value in metrics.values())
        success = (not invalid and metrics["footprint_margin_m"] >= -self.NUMERIC_TOLERANCE_M
                   and abs(metrics["surface_height_error_m"]) <= self.SURFACE_HEIGHT_TOLERANCE_M)
        return TaskEvaluation(
            reward=float(success and not self._success_awarded), success=success, failure=invalid,
            metrics=metrics, language_feedback="Workpiece or target pose is non-finite." if invalid else "",
        )

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Report the source, destination, and current geometric placement errors."""
        return {**super().get_task_info(observation, action), "task_id": self.TASK_ID,
                "object_id": self.OBJECT_ID, "source_region": self.source_region_id,
                "target_region": self.target_region_id,
                "surface_height_tolerance_m": self.SURFACE_HEIGHT_TOLERANCE_M,
                **self._placement_metrics()}
