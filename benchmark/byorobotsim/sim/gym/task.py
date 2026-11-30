"""Gymnasium base class for engine-neutral robot task environments."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
from random import Random
from typing import Any, Mapping
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from gymnasium import spaces

from ..engines import EngineName
from ..engines.base import BaseRuntime, SimulationConfig
from ..core import (
    ArmModule,
    CompositeRobot,
    ToolModule,
    JointModule,
    JointPose,
    RobotMount,
    RobotSpec,
    Workspace,
    load_embodiment,
    load_robot_mounts,
    primary_robot_mount,
    resolve_workspace,
    validate_secondary_robot_mounts,
)
from ..core.mount import resolve_robot_attachments
from ..core.mount_initialization import MountConstraintError, mount_pose_error, solve_mount_pose
from ..core.spatial import compose_transform
from ..core.document_validation import load_validated_document
from ..core.spatial import quat_mul, rotate_vec
from ..core.workspace_library import normalized_asset_support_offset
from ..core.workspace import ArticulatedAsset, NormalizedObjectAsset, WorkspaceArticulation, WorkspaceObject
from .base import RobotAction, RobotGymnasium, RobotGymnasiumConfig
from .composition import compose_robots


SCENARIO_SURFACE_CLEARANCE_M = 0.001
MODULE_COST_PATH = Path(__file__).with_name("module_cost.json")


@dataclass(frozen=True)
class TaskEvaluation:
    """One immutable evaluation of the post-control-interval task state."""

    reward: float
    success: bool
    failure: bool = False
    metrics: Mapping[str, Any] = field(default_factory=dict)
    language_feedback: str = ""


def _initial_pose(
    robot: CompositeRobot,
    robot_defaults: Mapping[str, float],
    instance_overrides: Mapping[str, Any],
) -> JointPose:
    """Merge robot default positions with instance-specific initial-pose overrides."""
    positions = dict(robot.joint_pose_zero().positions_rad)
    for control in robot.gripper_controls.values():
        positions.update(control.open_targets)
    positions.update(robot_defaults)
    positions.update(instance_overrides)
    pose = JointPose(positions)
    robot.forward_kinematics(pose)
    return pose


def _scenario_surface_support_offset(
    raw_object: Mapping[str, Any], task_path: Path,
    orientation: tuple[float, float, float, float],
) -> float:
    """Return the root lift that seats one scenario object on its placement surface."""
    if "box" in raw_object:
        half_extents = tuple(float(value) * 0.5 for value in raw_object["box"]["size_m"])
        lowest = min(
            rotate_vec(orientation, (x, y, z))[2]
            for x in (-half_extents[0], half_extents[0])
            for y in (-half_extents[1], half_extents[1])
            for z in (-half_extents[2], half_extents[2])
        )
        return max(0.0, -lowest)
    if "sphere" in raw_object:
        return float(raw_object["sphere"]["radius_m"])
    asset_path = Path(raw_object["asset"]["path"])
    if not asset_path.is_absolute():
        asset_path = (task_path.parent / asset_path).resolve()
    return normalized_asset_support_offset(
        asset_path, float(raw_object.get("scale", 1.0)), orientation,
    )


def _apply_initial_states(workspace: Workspace, states: Mapping[str, Any]) -> Workspace:
    """Resolve declarative joint poses into the scene records restored by each engine."""
    collections = {
        name: dict(getattr(workspace, name))
        for name in ("fixture_articulations", "objects", "task_objects")
    }
    for entity_id, state in states.items():
        collection = next((items for items in collections.values() if entity_id in items), None)
        if collection is None or not isinstance(collection[entity_id], (WorkspaceArticulation, WorkspaceObject)):
            raise ValueError(f"Initial state requires an articulated object: '{entity_id}'")
        item = collection[entity_id]
        source = item.source
        if isinstance(source, ArticulatedAsset):
            limits = {joint.id: joint.limits for joint in source.joints if joint.type != "fixed"}
        else:
            path = source.sapien_path if isinstance(source, NormalizedObjectAsset) else source.path
            limits = {}
            for joint in ET.parse(path).getroot().findall("joint"):
                kind = joint.get("type")
                if kind not in {"revolute", "continuous", "prismatic"}:
                    continue
                limit = joint.find("limit")
                scale = source.scale if kind == "prismatic" else 1.0
                limits[joint.attrib["name"]] = (
                    tuple(float(limit.attrib[key]) * scale for key in ("lower", "upper"))
                    if kind != "continuous" and limit is not None else None
                )
        if not limits:
            raise ValueError(f"Initial state object '{entity_id}' has no movable joints")
        overrides = {}
        if "default_joint_position" in state:
            overrides.update(dict.fromkeys(limits, state["default_joint_position"]))
        if "primary_joint_position" in state:
            primary = next(iter(item.initial_joint_positions), None)
            if primary is None:
                raise ValueError(f"Initial state object '{entity_id}' has no authored primary joint")
            overrides[primary] = state["primary_joint_position"]
        overrides.update(state.get("joint_positions", {}))
        positions = dict(item.initial_joint_positions)
        for joint_id, value in overrides.items():
            if joint_id not in limits:
                raise ValueError(f"Initial state '{entity_id}' references unknown joint '{joint_id}'")
            bounds = limits[joint_id]
            if isinstance(value, str):
                if bounds is None or not all(math.isfinite(bound) for bound in bounds):
                    raise ValueError(f"Initial state '{entity_id}/{joint_id}' requires finite limits")
                if value == "lower":
                    value = bounds[0]
                elif value == "upper":
                    value = bounds[1]
                elif value == "farthest":
                    value = bounds[0] if abs(bounds[0]) > abs(bounds[1]) else bounds[1]
                else:
                    raise ValueError(f"Unknown initial joint position: '{value}'")
            position = float(value)
            if not math.isfinite(position) or (bounds is not None and not bounds[0] <= position <= bounds[1]):
                raise ValueError(f"Initial state '{entity_id}/{joint_id}' is non-finite or outside joint limits")
            positions[joint_id] = position
        collection[entity_id] = replace(item, initial_joint_positions=positions)
    return replace(workspace, **collections)


def compose_task_workspace(workspace: Workspace, task: Mapping[str, Any], task_path: Path) -> Workspace:
    """Add scenario objects using the same surface seating as task environments."""
    task_id = task["id"]
    excluded = set(task["scenario"].get("exclude_workspace_objects", ()))
    unknown = excluded.difference(workspace.objects)
    if unknown:
        raise ValueError(f"Task '{task_id}' excludes unknown persistent objects: {sorted(unknown)}")
    if excluded:
        workspace = replace(workspace, objects={
            key: value for key, value in workspace.objects.items() if key not in excluded
        })
    states = task["scenario"].get("initial_states", {})
    task_object_ids = {raw["id"] for raw in task["scenario"]["objects"]}
    # Fixture poses must be resolved before seating objects on articulated regions.
    workspace = _apply_initial_states(workspace, {
        key: value for key, value in states.items() if key not in task_object_ids
    })
    scenario = {"objects": []}
    for raw in task["scenario"]["objects"]:
        placement = raw["placement"]
        region_id = placement["region"]
        if region_id not in workspace.regions:
            raise ValueError(
                f"Task '{task_id}' requires workspace region '{region_id}'"
            )
        region = workspace.regions[region_id]
        if region.kind != "surface":
            raise ValueError(
                f"Task '{task_id}' requires surface region '{region_id}' "
                "for scenario object placement"
            )
        object_offset = tuple(float(value) for value in placement.get("offset_m", (0.0, 0.0, 0.0)))
        object_quaternion = tuple(
            float(value) for value in placement.get("quaternion_wxyz", (1.0, 0.0, 0.0, 0.0))
        )
        support_offset = (
            _scenario_surface_support_offset(raw, task_path, object_quaternion)
            + SCENARIO_SURFACE_CLEARANCE_M
            if placement.get("seat_entity", True) else 0.0
        )
        position, quaternion = workspace.region_world_pose(
            region_id,
            (
                object_offset[0], object_offset[1],
                object_offset[2] + support_offset,
            ),
        )
        quaternion = quat_mul(quaternion, object_quaternion)

        scenario["objects"].append({
            key: value for key, value in raw.items() if key != "placement"
        } | {"pose": {"position_m": position, "quaternion_wxyz": quaternion}})

    workspace = workspace.compose(
        Workspace.task_objects_from_document(scenario, task_path)
    )
    return _apply_initial_states(workspace, {
        key: value for key, value in states.items() if key in task_object_ids
    })


class RobotTaskGymnasium(RobotGymnasium):
    """Run mounted robot instances in a shared workspace with task-policy hooks."""

    ENV_ROOT = Path(__file__).resolve().parents[2] / "envs"
    TASK_ID = ""

    def build_scene(
        self,
        *,
        robot_path: str | Path | Mapping[str, str | Path],
        mount_path: str | Path,
        workspace_layout: str | None = None,
        workspace_style: str | None = None,
        workspace_seed: int | None = None,
    ) -> tuple[dict[str, CompositeRobot], Workspace, dict[str, tuple[RobotMount, ...]], dict[str, JointPose]]:
        """Compose this task from the repository environment sources.

        A single hardware path uses the key ``robot``; a mapping supplies named
        hardware inputs referenced by mount.yaml. Inputs can also be installed
        embodiment IDs, asset directories, dataset configs, or URDF files.
        Paths are relative to the caller.
        Instance IDs from the mount manifest become action dictionary keys.
        """
        task_id = self.TASK_ID
        if not task_id:
            raise ValueError(f"{type(self).__name__} must define a non-empty TASK_ID")
        mount_document = load_validated_document(mount_path, schema_name="robot.mount.schema.yaml")
        robot_declarations = mount_document["robots"]
        hardware_paths = dict(robot_path) if isinstance(robot_path, Mapping) else {"robot": robot_path}

        # Resolve task manifest
        env_root = self.ENV_ROOT
        task_root = env_root / "task"
        task_path = task_root / f"{task_id}.yaml"
        if not task_path.is_file():
            task_paths = tuple(sorted(task_root.rglob(f"{task_id}.yaml")))
            if len(task_paths) != 1:
                raise FileNotFoundError(
                    f"Expected exactly one task manifest for '{task_id}' under "
                    f"'{task_root}', found {len(task_paths)}"
                )
            task_path = task_paths[0]
        task = load_validated_document(
            task_path, schema_name="task.schema.yaml",
        )
        self.task_document = task

        # Resolve workspace for the task's declared type, and user defined layout, and style
        workspace, selection = resolve_workspace(
            env_root / "workspace", task["workspace_type"],
            workspace_layout=workspace_layout, workspace_style=workspace_style,
            rng=Random(workspace_seed),
        )
        self.workspace_selection = selection

        workspace = compose_task_workspace(workspace, task, task_path)
        robots, mounts, initial_poses = {}, {}, {}
        for robot_id, robot_config in robot_declarations.items():
            hardware_id = robot_config["robot"]
            if hardware_id not in hardware_paths:
                raise ValueError(f"Mount manifest references missing robot hardware input: {hardware_id}")
            hardware_path = Path(hardware_paths[hardware_id])
            if hardware_path.suffix in {".yaml", ".yml"} and hardware_path.is_file():
                hardware_document = yaml.safe_load(hardware_path.read_text(encoding="utf-8"))
                is_modular = isinstance(hardware_document, Mapping) and "modules" in hardware_document
            else:
                is_modular = False
            if is_modular:
                robot_spec = RobotSpec.from_yaml(hardware_path)
                robot = CompositeRobot.from_spec(robot_spec)
            else:
                robot_spec = load_embodiment(hardware_path)
                robot = robot_spec.robot
            robots[robot_id] = robot
            initial_poses[robot_id] = _initial_pose(
                robot, robot_spec.initial_pose_rad, robot_config.get("initial_pose_rad", {}),
            )
            mounts[robot_id] = load_robot_mounts(robot, workspace, robot_config["mounts"])
        return robots, workspace, mounts, initial_poses

    def __init__(
        self,
        robot: CompositeRobot | Mapping[str, CompositeRobot],
        workspace: Workspace,
        *,
        mounts: tuple[RobotMount, ...] | Mapping[str, tuple[RobotMount, ...]] = (),
        engine: EngineName | str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
        initial_pose: JointPose | Mapping[str, JointPose] | None = None,
    ) -> None:
        """Create a complete task runtime from resolved, typed declarations."""
        if not isinstance(workspace, Workspace):
            raise TypeError("workspace must be a Workspace")
        self.workspace = workspace
        self.task_document = getattr(self, "task_document", {})
        robot_joint_ids = None
        if isinstance(robot, Mapping):
            self.robots = dict(robot)
            if not isinstance(mounts, Mapping):
                raise TypeError("Multiple robot declarations require mounts keyed by robot ID")
            self.mounts_by_robot = dict(mounts)
            if initial_pose is None:
                initial_pose = {key: value.joint_pose_zero() for key, value in robot.items()}
            if not isinstance(initial_pose, Mapping):
                raise TypeError("Robot declarations require initial poses keyed by robot ID")
            robot, mounts, initial_pose, robot_joint_ids = compose_robots(
                self.robots, workspace, self.mounts_by_robot, initial_pose,
            )
        else:
            if isinstance(mounts, Mapping) or isinstance(initial_pose, Mapping):
                raise TypeError("A single CompositeRobot requires a mount tuple and one JointPose")
            self.robots = {robot.name: robot}
            self.mounts_by_robot = {robot.name: tuple(mounts)}
        self.module_cost = self._calculate_module_cost()
        self.mounts = tuple(mounts)
        if any(not isinstance(mount, RobotMount) for mount in self.mounts):
            raise TypeError("mounts must contain only RobotMount instances")
        primary_robot_mount(self.mounts)
        validate_secondary_robot_mounts(robot, workspace, self.mounts)
        initial_pose = solve_mount_pose(
            robot, workspace, self.mounts, initial_pose or robot.joint_pose_zero(),
        )
        self._evaluation: TaskEvaluation | None = None
        self._success_awarded = False
        self._task_observation_spaces: dict[str, spaces.Space[Any]] = {}
        super().__init__(
            robot, engine=engine, sim_config=sim_config,
            gym_config=gym_config, initial_pose=initial_pose, robot_joint_ids=robot_joint_ids,
        )
        self._joint_effort_sums = dict.fromkeys(self.joint_ids, 0.0)
        self._effort_timestep_count = 0
        if self.gym_config.allow_privileged_obs:
            self._include_privileged_observation_space()

    def _calculate_module_cost(self) -> float:
        """Return the configured total cost of every resolved robot module."""
        raw_costs = json.loads(MODULE_COST_PATH.read_text(encoding="utf-8"))
        if not isinstance(raw_costs, Mapping):
            raise ValueError("Module costs must be a JSON object")
        joint_costs = raw_costs.get("joint")
        if not isinstance(joint_costs, Mapping):
            raise ValueError("Module costs must define a 'joint' cost object")

        def cost_value(value: Any, label: str) -> float:
            """Validate and return one finite non-negative module cost."""
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"Module cost '{label}' must be numeric")
            cost = float(value)
            if not math.isfinite(cost) or cost < 0.0:
                raise ValueError(f"Module cost '{label}' must be finite and non-negative")
            return cost

        arm_cost = cost_value(raw_costs.get("arm"), "arm")
        tool_cost = cost_value(raw_costs.get("tool"), "tool")
        total = 0.0
        for robot in self.robots.values():
            topology = robot.voxel or robot.base_structure
            if topology is None:
                # Imported hardware without a support has no modules to price.
                continue
            for module in topology.modules.values():
                if isinstance(module, ArmModule):
                    total += arm_cost
                elif isinstance(module, ToolModule):
                    total += tool_cost
                elif isinstance(module, JointModule) and module.motorized:
                    torque_key = f"{module.profile_spec.rated_torque_nm:g}"
                    if torque_key not in joint_costs:
                        raise ValueError(
                            f"Module costs do not define a {torque_key} Nm joint"
                        )
                    total += cost_value(joint_costs[torque_key], f"joint/{torque_key}")
        return total

    @property
    def effort_efficiency(self) -> float:
        """Return total absolute effort across joints, averaged over control timesteps."""
        if self._effort_timestep_count == 0:
            return 0.0
        return sum(self._joint_effort_sums.values()) / self._effort_timestep_count

    def _record_joint_effort(self) -> None:
        """Accumulate one absolute effort sample per joint after a control interval."""
        efforts = {
            joint_id: abs(float(self.runtime.get_joint_state(joint_id).effort))
            for joint_id in self.joint_ids
        }
        if any(not math.isfinite(effort) for effort in efforts.values()):
            raise ValueError("Joint effort samples must be finite")
        for joint_id, effort in efforts.items():
            self._joint_effort_sums[joint_id] += effort
        self._effort_timestep_count += 1

    def _include_privileged_observation_space(self) -> None:
        """Expose the declared task spaces as one nested observation group."""
        self.observation_space = spaces.Dict({
            **{
                key: space for key, space in self.observation_space.spaces.items()
                if key != "privileged_obs"
            },
            "privileged_obs": spaces.Dict(self._task_observation_spaces),
        })

    def extend_observation_space(
        self, task_spaces: Mapping[str, spaces.Space[Any]]
    ) -> None:
        """Add fixed-shape task observations to the privileged observation group."""
        duplicate = set(task_spaces).intersection(self._task_observation_spaces)
        if duplicate:
            labels = ", ".join(sorted(duplicate))
            raise ValueError(f"Task observation keys are already declared: {labels}")
        self._task_observation_spaces.update(task_spaces)
        if self.gym_config.allow_privileged_obs:
            self._include_privileged_observation_space()

    def observe_task(self) -> Mapping[str, np.ndarray]:
        """Return subclass privileged observations declared by the task."""
        return {}

    def observe(self) -> dict[str, Any]:
        """Return basic observations and optionally nested privileged task state."""
        observation = super().observe()
        if not self.gym_config.allow_privileged_obs:
            return observation
        task_observation = dict(self.observe_task())
        if set(task_observation) != set(self._task_observation_spaces):
            raise ValueError("observe_task keys must match the task observation spaces")
        observation["privileged_obs"] = task_observation
        if not self.observation_space.contains(observation):
            raise ValueError("Task observation is not contained by observation_space")
        return observation

    def _create_runtime(self, sim_config: SimulationConfig) -> BaseRuntime:
        """Serialize the complete task scene and create its runtime."""
        self.engine.serialize_robot(self.robot)
        self.engine.serialize_scene(self.workspace, mounts=self.mounts)
        runtime = self.engine.create_runtime(sim_config)
        return runtime

    def _restore_initial_state(self) -> None:
        """Reset the workspace, then fit all mounts before applying motor targets."""
        self._mount_constraint_failed = False
        self.runtime.reset()
        body_poses = {}
        for attachment in resolve_robot_attachments(self.robot, self.workspace, self.mounts):
            frame = attachment.workspace_frame
            pose = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
            body_poses[(frame.entity_id, frame.link_id)] = (pose.position, pose.quaternion)
        def accept_pose(candidate: JointPose) -> bool:
            """Use native scene collisions to choose a non-penetrating IK branch."""
            self.runtime.set_joint_pose(candidate.positions_rad)
            return not any(
                "robot" in (contact.entity_a, contact.entity_b)
                and (contact.depth_m is None or contact.depth_m > 0.001)
                for contact in self.runtime.contacts()
            )

        pose = solve_mount_pose(self.robot, self.workspace, self.mounts, self.initial_pose,
                                body_poses=body_poses, accept_pose=accept_pose)
        self.initial_pose = pose
        self.runtime.set_joint_pose(pose.positions_rad)
        self.runtime.set_targets({key: value for key, value in pose.positions_rad.items()
                                  if key in self._action_joint_ids})
        self._validate_mount_constraints()

    def _validate_mount_constraints(self) -> None:
        """Reject non-finite or separated attachments, allowing native solver compliance."""
        for attachment in resolve_robot_attachments(self.robot, self.workspace, self.mounts):
            frame = attachment.workspace_frame
            body = self.runtime.entity_pose(frame.entity_id, link_id=frame.link_id)
            link = self.runtime.robot_link_pose(attachment.robot_link_id)
            expected = compose_transform(body.position, body.quaternion, *attachment.robot_in_workspace)
            error = mount_pose_error((link.position, link.quaternion), expected)
            translation = float(np.linalg.norm(error[:3]))
            rotation = float(np.linalg.norm(error[3:]))
            if not np.isfinite(error).all() or translation > 0.01 or rotation > 0.1:
                self._mount_constraint_failed = True
                raise MountConstraintError(
                    f"Mount '{attachment.robot_link_id}' to '{frame.entity_id}/{frame.link_id}' "
                    f"separated: {translation:.6g} m, {rotation:.6g} rad. "
                    "Reset the environment before continuing."
                )

    def step(self, action: RobotAction) -> tuple[dict[str, np.ndarray], float, bool, bool, dict[str, Any]]:
        """Require reset after a broken attachment instead of continuing invalid physics."""
        if self._mount_constraint_failed:
            raise MountConstraintError("A mount constraint failed; reset the environment before stepping")
        return super().step(action)

    def evaluate_task(self) -> TaskEvaluation:
        """Evaluate task policy once after a completed control interval."""
        return TaskEvaluation(0.0, False)

    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Clear episode-local task evaluation and reward bookkeeping."""
        del options
        self._evaluation = None
        self._success_awarded = False
        self._joint_effort_sums = dict.fromkeys(self.joint_ids, 0.0)
        self._effort_timestep_count = 0

    def after_step(self) -> None:
        """Cache exactly one task evaluation for the completed interval."""
        self._validate_mount_constraints()
        self._record_joint_effort()
        evaluation = self.evaluate_task()
        if not isinstance(evaluation, TaskEvaluation):
            raise TypeError("evaluate_task must return TaskEvaluation")
        self._evaluation = evaluation
        if evaluation.success:
            self._success_awarded = True

    def _current_evaluation(self) -> TaskEvaluation:
        """Return the cached evaluation required by post-step hooks."""
        if self._evaluation is None:
            return TaskEvaluation(0.0, False)
        return self._evaluation

    def compute_reward(self, observation: Mapping[str, np.ndarray], action: RobotAction) -> float:
        """Return the cached post-step task reward."""
        del observation, action
        return self._current_evaluation().reward

    def is_terminated(self, observation: Mapping[str, np.ndarray]) -> bool:
        """Terminate on cached task success or failure."""
        del observation
        evaluation = self._current_evaluation()
        return evaluation.success or evaluation.failure

    def get_task_info(
        self, observation: Mapping[str, np.ndarray], action: RobotAction | None
    ) -> Mapping[str, Any]:
        """Expose standard task outcome fields and evaluator metrics."""
        del observation, action
        evaluation = self._current_evaluation()
        selection = getattr(self, "workspace_selection", None)
        workspace_info = {} if selection is None else {
            "workspace_type": selection.workspace_type,
            "workspace_layout": selection.layout_id,
            "workspace_style": selection.style_id,
        }
        return {
            "success": evaluation.success,
            "failure": evaluation.failure,
            **workspace_info,
            **self._language_info(),
            **dict(evaluation.metrics),
            "language_feedback": evaluation.language_feedback,
            "module_cost": self.module_cost,
            "effort_efficiency": self.effort_efficiency,
        }

    def _language_info(self) -> Mapping[str, str]:
        """Return static natural-language annotations declared by library tasks."""
        language = self.task_document.get("language", {})
        metadata = self.task_document.get("metadata", {})
        info: dict[str, str] = {}
        if "canonical" in language:
            info["instruction"] = language["canonical"]
        if "description" in metadata:
            info["task_description"] = metadata["description"]
        return info
