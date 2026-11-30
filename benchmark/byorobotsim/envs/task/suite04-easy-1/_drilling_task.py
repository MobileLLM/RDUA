"""Track completed bore sets and withdrawal using the bundled passive driller."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
from pathlib import Path
from typing import Any, Mapping
from urllib.parse import quote

import numpy as np
from gymnasium import spaces

from byorobotsim.sim import RobotGymnasiumConfig, RobotTaskGymnasium, SimulationConfig, TaskEvaluation
from byorobotsim.sim.core.robot import GeometrySpec
from byorobotsim.sim.core.spatial import quat_from_axis_angle, quat_mul, rotate_vec
from byorobotsim.sim.core.workspace import Workspace, WorkspaceBody
from byorobotsim.sim.engines.base.naming import robot_link
from byorobotsim.tool_data import TOOL_ROOT

from .._observations import frame_array, frame_space


@dataclass(frozen=True)
class DrillingHole:
    """Bind one numbered bore to its physical panel, geometry, and backing."""

    number: int
    region_id: str
    panel_id: str
    mouth: np.ndarray
    radius: float
    depth: float
    backstop_id: str


class DrillingTask(RobotTaskGymnasium):
    """Complete every requested physical insertion and any required withdrawal."""

    TARGET_HOLES: tuple[int, ...]
    REQUIRE_WITHDRAWAL = False
    BLUE_RING_HOLE: int | None = None
    GAP_TOLERANCE_M = .00005
    MAX_PENETRATION_M = .0005
    GEOMETRY_TOLERANCE_M = .00001
    WITHDRAWAL_CLEARANCE_M = .005

    @staticmethod
    def hole_region_id(number: int) -> str:
        """Map front-view numbering to the workspace's bottom-to-top region rows."""
        return f"hole_r{3 - (number - 1) // 3}_c{(number - 1) % 3 + 1}"

    @classmethod
    def preview_workspace(cls, workspace: Workspace, *, seed: int = 0) -> Workspace:
        """Add the same non-colliding blue annulus to runtime and preview scenes."""
        del seed
        if cls.BLUE_RING_HOLE is None:
            return workspace
        position, quaternion = workspace.region_world_pose(cls.hole_region_id(cls.BLUE_RING_HOLE))
        position = tuple(np.asarray(position) + rotate_vec(quaternion, (0., 0., .0005)))
        # Overlapping radial strips form an open annulus; nothing covers the bore.
        radius, half_width, segments = .02125, .00875, 64
        half_tangent = .030 * np.tan(np.pi / segments)
        visuals = []
        for index in range(segments):
            angle = 2 * np.pi * index / segments
            transform = ((radius * np.cos(angle), radius * np.sin(angle), 0.),
                         quat_from_axis_angle((0., 0., 1.), float(angle)))
            visuals.append(GeometrySpec(f"ring_{index:02d}", "box", (half_width, half_tangent, .0002),
                                        transform=transform, rgba=(.015, .12, .95, 1.)))
        marker = WorkspaceBody("blue_hole_ring", pose=(position, quaternion), visuals=tuple(visuals))
        return replace(workspace, fixtures={**workspace.fixtures, marker.id: marker})

    def __init__(
        self, *, robot_path: str | Path | Mapping[str, str | Path], mount_path: str | Path,
        workspace_layout: str | None = None, workspace_style: str | None = None,
        workspace_seed: int | None = None, engine: str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
    ) -> None:
        """Resolve all requested bores and verify the unchanged installed driller."""
        robots, workspace, mounts, initial_pose = self.build_scene(
            robot_path=robot_path, mount_path=mount_path, workspace_layout=workspace_layout,
            workspace_style=workspace_style, workspace_seed=workspace_seed,
        )
        if not self.TARGET_HOLES or len(set(self.TARGET_HOLES)) != len(self.TARGET_HOLES):
            raise ValueError("Drilling targets must be a nonempty set of distinct numbered bores")
        expected = {f"target_hole_{number}": self.hole_region_id(number) for number in self.TARGET_HOLES}
        if self.task_document["region_bindings"] != expected:
            raise ValueError("Task targets must match the manifest's physical hole bindings")
        if self.BLUE_RING_HOLE is not None and self.TARGET_HOLES != (self.BLUE_RING_HOLE,):
            raise ValueError("The blue-ring task must target exactly the visibly marked hole")
        self.holes: dict[int, DrillingHole] = {}
        for number, region_id in zip(self.TARGET_HOLES, expected.values()):
            panel_id = workspace.regions[region_id].frame.entity_id
            panel = workspace.fixture_articulations[panel_id].source
            metadata = json.loads((panel.root / "asset.json").read_text())
            hole = next(item for item in metadata["holes"] if item["number"] == number)
            if region_id != hole["id"]:
                raise ValueError("Task number must match the panel's physical hole label")
            backstop_id = "drill_backstop_left" if panel_id == "drilling_panel_left" else "drill_backstop"
            if backstop_id not in workspace.bodies:
                raise ValueError("Drilling requires the fixed bore-bottom backing surface")
            self.holes[number] = DrillingHole(number, region_id, panel_id, np.asarray(hole["center_m"], dtype=float),
                                              hole["diameter_m"] / 2, hole["depth_m"], backstop_id)
        workspace = self.preview_workspace(workspace)
        profile = json.loads((TOOL_ROOT / "driller/manifest.json").read_text())
        self._rod_shape = profile["links"]["rod"]["collisions"][0]
        self._rod_radius, self._rod_half_length = self._rod_shape["size"]
        if any(hole.radius <= self._rod_radius or hole.depth >= 2 * self._rod_half_length
               for hole in self.holes.values()):
            raise ValueError("Bore must clear the rod and remain shallower than its exposed length")
        # Resolve the actual installed mesh, rather than accepting arbitrary link names.
        candidates = []
        for owner, robot in robots.items():
            for link in robot.links:
                if any(geometry.mesh is not None and robot.meshes[geometry.mesh].source_path ==
                       TOOL_ROOT / "driller/meshes/rod.obj" for geometry in link.visuals):
                    candidates.append((owner, link))
        if len(candidates) != 1:
            raise ValueError("Each drilling scene requires exactly one bundled driller tool")
        owner, rod = candidates[0]
        if len(rod.collisions) != 1 or rod.collisions[0].shape != "cylinder":
            raise ValueError("Driller must retain its cylindrical rod collision geometry")
        if not np.allclose(rod.collisions[0].size, self._rod_shape["size"]):
            raise ValueError("Driller collision dimensions disagree with its tool profile")
        self._completed = False
        self._drilled_holes: set[int] = set()
        self._withdrawn_holes: set[int] = set()
        self._invalid_state = False
        super().__init__(robots, workspace, mounts=mounts, engine=engine, sim_config=sim_config,
                         gym_config=gym_config, initial_pose=initial_pose)
        # compose_robots retains the first robot's IDs and scopes subsequent ones.
        self.rod_link_id = rod.id if owner == next(iter(robots)) else f"{quote(owner, safe='')}/{quote(rod.id, safe='')}"
        self._rod_contacts = {self.rod_link_id, robot_link(self.rod_link_id)}
        self.extend_observation_space({"hole_frame": spaces.Sequence(frame_space(), stack=True)})

    def tool_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """Read the live rod's end-face center and its forward cylinder axis."""
        pose = self.runtime.robot_link_pose(self.rod_link_id)
        axis = np.asarray(rotate_vec(pose.quaternion, (0., 0., 1.)))
        end = np.asarray(self._rod_shape["position_m"]) + np.array([0., 0., self._rod_half_length])
        tip = np.asarray(pose.position) + rotate_vec(pose.quaternion, tuple(end))
        return tip, axis

    def insertion_metrics(self, number: int | None = None) -> dict[str, Any]:
        """Check the rod throughout the bore, shoulder clearance, and actual bottom contact."""
        hole = self.holes[self.TARGET_HOLES[0] if number is None else number]
        panel = self.runtime.entity_pose(hole.panel_id, link_id="base")
        rod = self.runtime.robot_link_pose(self.rod_link_id)
        if (not np.isfinite([*panel.position, *panel.quaternion, *rod.position, *rod.quaternion]).all()
                or abs(np.linalg.norm(rod.quaternion) - 1.) > .001
                or abs(np.linalg.norm(panel.quaternion) - 1.) > .001):
            return {"valid": False, "hole_number": hole.number, "fully_inserted": False,
                    "tip_contact": False, "fully_withdrawn": False}
        rotation = np.asarray([rotate_vec(panel.quaternion, axis) for axis in np.eye(3)]).T
        tip, axis = self.tool_pose()
        local_tip = (tip - panel.position) @ rotation - hole.mouth
        local_axis = axis @ rotation
        forward = float(local_axis[1])
        depth = float(local_tip[1])
        margin, shoulder_depth = -1., 1.
        if forward > .5:
            # An oblique cylinder cuts an ellipse at each bore cross-section.
            # Endpoint bounds contain the entire straight axis between mouth and bottom.
            cross_sections = np.array([local_tip + (d - depth) / forward * local_axis for d in (0., hole.depth)])
            margin = float(hole.radius - self._rod_radius / forward
                           - np.max(np.linalg.norm(cross_sections[:, [0, 2]], axis=1)))
            shoulder_depth = depth - 2 * self._rod_half_length * forward
            # Include the leading edge of the chuck's larger end face when tilted.
            shoulder_depth += .020 * np.sqrt(max(0., 1 - forward ** 2))
        contact = False
        for item in self.runtime.contacts():
            if item.entity_a == hole.backstop_id and item.body_b in self._rod_contacts:
                contact = True
            if item.entity_b == hole.backstop_id and item.body_a in self._rod_contacts:
                contact = True
        fully_inserted = (forward > .5 and margin >= -self.GEOMETRY_TOLERANCE_M
                          and shoulder_depth <= self.GEOMETRY_TOLERANCE_M
                          and hole.depth - self.GAP_TOLERANCE_M <= depth <= hole.depth + self.MAX_PENETRATION_M)
        # Include both cylinder end faces and the tilted radius when measuring full withdrawal.
        frontmost_depth = max(depth, depth - 2 * self._rod_half_length * forward)
        frontmost_depth += self._rod_radius * np.sqrt(max(0., 1 - forward ** 2))
        return {"valid": True, "hole_number": hole.number, "insertion_depth_m": depth,
                "required_depth_m": hole.depth, "bore_clearance_m": margin,
                "axis_cosine": forward, "shoulder_depth_m": float(shoulder_depth),
                "fully_inserted": bool(fully_inserted), "tip_contact": contact,
                "rod_frontmost_depth_m": float(frontmost_depth),
                "fully_withdrawn": bool(frontmost_depth <= -self.WITHDRAWAL_CLEARANCE_M)}

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear all insertion, withdrawal, failure, and reward history on reset."""
        super().on_reset(options)
        self._completed = False
        self._drilled_holes.clear()
        self._withdrawn_holes.clear()
        self._invalid_state = False

    def _sample_insertion(self) -> dict[int, dict[str, Any]]:
        """Latch distinct physical insertions and subsequent full withdrawals each tick."""
        metrics = {number: self.insertion_metrics(number) for number in self.TARGET_HOLES}
        self._invalid_state |= any(not item["valid"] for item in metrics.values())
        if self._invalid_state:
            return metrics
        for number, item in metrics.items():
            if number in self._drilled_holes and item["fully_withdrawn"]:
                self._withdrawn_holes.add(number)
            if item["fully_inserted"] and item["tip_contact"]:
                self._drilled_holes.add(number)
        inserted = set(self.TARGET_HOLES).issubset(self._drilled_holes)
        withdrawn = not self.REQUIRE_WITHDRAWAL or set(self.TARGET_HOLES).issubset(self._withdrawn_holes)
        self._completed |= inserted and withdrawn
        return metrics

    def step(self, action: Mapping[str, np.ndarray]) -> tuple:
        """Sample each physics tick so a brief bottom touch survives the control interval."""
        if self._mount_constraint_failed:
            return super().step(action)
        bounded = self._validated_action(action)
        targets = self.action_to_targets(bounded)
        self.before_step(bounded, targets)
        self.runtime.set_targets(targets)
        self._sample_insertion()
        for _ in range(self._physics_steps_per_action):
            self.runtime.step(1)
            self._sample_insertion()
        self._reset_camera_frames()
        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded))
        limit = self.gym_config.max_episode_time_sec
        truncated = bool((limit is not None and self.runtime.time >= limit - 1e-9)
                         or self.is_truncated(observation))
        return observation, reward, self.is_terminated(observation), truncated, self._info(observation, action=bounded)

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Expose remaining bore frames, retaining hole 5 until withdrawal finishes."""
        frames = []
        completed = self._withdrawn_holes if self.REQUIRE_WITHDRAWAL else self._drilled_holes
        half_sqrt = float(np.sqrt(.5))
        for number, hole in self.holes.items():
            if number in completed:
                continue
            pose = self.runtime.entity_pose(hole.panel_id, link_id="base")
            mouth = np.asarray(pose.position) + rotate_vec(pose.quaternion, tuple(hole.mouth))
            # Panel +Y is the drilling direction, including the rotated left panel.
            quaternion = quat_mul(pose.quaternion, (half_sqrt, -half_sqrt, 0., 0.))
            frames.append(frame_array(mouth, quaternion))
        return {"hole_frame": np.asarray(frames, dtype=np.float32).reshape(-1, 7)}

    def progress_metrics(self) -> dict[str, Any]:
        """Describe insertion and pending withdrawal progress consistently after reset or step."""
        return {"target_holes": list(self.TARGET_HOLES), "completed_holes": sorted(self._drilled_holes),
                "remaining_holes": [number for number in self.TARGET_HOLES if number not in self._drilled_holes],
                "withdrawn_holes": sorted(self._withdrawn_holes), "requires_withdrawal": self.REQUIRE_WITHDRAWAL,
                "pending_withdrawal_holes": [number for number in self.TARGET_HOLES
                                             if self.REQUIRE_WITHDRAWAL and number not in self._withdrawn_holes],
                "completed_count": len(self._drilled_holes), "target_count": len(self.TARGET_HOLES)}

    def evaluate_task(self) -> TaskEvaluation:
        """Award one sparse success only after the entire requested behavior completes."""
        holes = self._sample_insertion()
        invalid = self._invalid_state
        success = self._completed and not invalid
        metrics = {**self.progress_metrics(), "holes": {str(number): item for number, item in holes.items()}}
        return TaskEvaluation(float(success and not self._success_awarded), bool(success), invalid, metrics,
                              "Driller or panel pose is non-finite or invalid." if invalid else "")

    def get_task_info(self, observation: Mapping[str, Any], action: Mapping[str, np.ndarray] | None) -> Mapping[str, Any]:
        """Expose target bindings, progress, and per-hole physical diagnostics."""
        return {**super().get_task_info(observation, action), **self.progress_metrics(), "task_id": self.TASK_ID,
                "target_regions": [hole.region_id for hole in self.holes.values()],
                "driller_rod_link": self.rod_link_id, "blue_ring_hole": self.BLUE_RING_HOLE,
                "insertion_completed": set(self.TARGET_HOLES).issubset(self._drilled_holes),
                "withdrawal_completed": self.REQUIRE_WITHDRAWAL and self._completed}
