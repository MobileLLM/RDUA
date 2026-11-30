"""Extensible Gymnasium environment for a resolved physical robot."""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from typing import Any, Literal, Mapping

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from ..engines import EngineName, get_engine
from ..engines.base import BaseRuntime, CameraFrame, JointState, SimulationConfig
from ..engines.base.runtime import validate_simulation_device
from ..core import CompositeRobot, JointPose


JointActionSpace = Literal["absolute_joint", "delta_joint"]
RobotAction = Mapping[str, np.ndarray]


@dataclass(frozen=True)
class RobotGymnasiumConfig:
    """Controller timing, episode settings, and square camera size in pixels."""

    control_timestep: float = 1.0 / 20.0
    max_episode_time_sec: float | None = None
    enable_visual: bool = False
    visual_observation_camera_ids: tuple[str, ...] = ()
    allow_privileged_obs: bool = False
    joint_action_space: JointActionSpace = "absolute_joint"
    joint_delta_limit: float = 0.0625
    simulation_device: str | None = None
    image_size: int = 512

    def __post_init__(self) -> None:
        """Validate timing, visualization, image size, and joint-action settings."""
        if self.simulation_device is not None:
            validate_simulation_device(self.simulation_device)
        if self.control_timestep <= 0.0:
            raise ValueError("control_timestep must be positive")
        if self.max_episode_time_sec is not None and self.max_episode_time_sec <= 0.0:
            raise ValueError("max_episode_time_sec must be positive when provided")
        if self.visual_observation_camera_ids and not self.enable_visual:
            raise ValueError("visual_observation_camera_ids requires enable_visual=True")
        if type(self.image_size) is not int or self.image_size < 1:
            raise ValueError("image_size must be a positive integer")
        if self.joint_action_space not in {"absolute_joint", "delta_joint"}:
            raise ValueError(
                "joint_action_space must be 'absolute_joint' or 'delta_joint'"
            )
        if not math.isfinite(self.joint_delta_limit) or self.joint_delta_limit <= 0.0:
            raise ValueError("joint_delta_limit must be finite and positive")


class RobotGymnasium(gym.Env):
    """Simulate a resolved articulation with actions grouped by robot instance.

    Subclasses can implement task behavior without replacing the Gymnasium
    control loop. Override ``compute_reward``, ``is_terminated``,
    ``is_truncated``, ``on_reset``, or ``get_task_info`` as needed.
    """

    metadata = {"render_modes": ["human", "rgb_array"]}

    def __init__(
        self,
        robot: CompositeRobot,
        *,
        engine: EngineName | str = "mujoco",
        sim_config: SimulationConfig = SimulationConfig(headless=True),
        gym_config: RobotGymnasiumConfig = RobotGymnasiumConfig(),
        initial_pose: JointPose | None = None,
        robot_joint_ids: Mapping[str, tuple[str, ...]] | None = None,
    ) -> None:
        """Create the robot runtime and configure its action-rate interface."""
        # Apply the size before serialization so rendering and calibration agree.
        resolution = (gym_config.image_size, gym_config.image_size)
        self.robot = replace(robot, cameras=tuple(
            replace(camera, resolution=resolution) for camera in robot.cameras
        ))
        workspace = getattr(self, "workspace", None)
        if workspace is not None:
            self.workspace = replace(workspace, rendering=replace(
                workspace.rendering, cameras=tuple(
                    replace(camera, resolution=resolution) for camera in workspace.rendering.cameras
                ),
            ))
        self.gym_config = gym_config
        self.sim_config = (
            replace(sim_config, graphics=True)
            if gym_config.enable_visual else sim_config
        )
        if gym_config.simulation_device is not None:
            self.sim_config = replace(self.sim_config, simulation_device=gym_config.simulation_device)
        self.initial_pose = initial_pose or robot.joint_pose_zero()
        robot.require_collision_free(self.initial_pose)

        # Initialize the engine and runtime for this robot.
        self.engine = get_engine(engine)
        self.runtime = self._create_runtime(self.sim_config)

        # Initialize camera frames and validate cam
        self._camera_frames: dict[str, CameraFrame] = {}
        self._camera_frame_time: float | None = None
        self._visual_camera_ids = tuple(gym_config.visual_observation_camera_ids)
        if self._visual_camera_ids:
            missing = set(self._visual_camera_ids).difference(self.runtime.camera_ids)
            if missing:
                raise ValueError(f"Unknown visual camera IDs: {', '.join(sorted(missing))}")

        workspace = getattr(self, "workspace", None)
        workspace_cameras = () if workspace is None else workspace.rendering.cameras
        self._camera_specs = {camera.id: camera for camera in (*self.robot.cameras, *workspace_cameras)}
        self._depth_camera_ids = tuple(
            camera_id for camera_id in self._visual_camera_ids
            if self._camera_specs[camera_id].depth
        )

        # Validate the control timestep
        ratio = gym_config.control_timestep / self.runtime.timestep
        self._physics_steps_per_action = round(ratio)
        if self._physics_steps_per_action < 1 or not math.isclose(
            ratio,
            self._physics_steps_per_action,
            rel_tol=0.0,
            abs_tol=1.0e-9,
        ):
            raise ValueError(
                "control_timestep must be an integer multiple of the physics timestep"
            )

        # Initialize stable physical-joint and logical-action order.
        self._joint_ids = tuple(self.runtime.joint_ids)
        self._joint_lower_rad, self._joint_upper_rad = self._joint_limits()
        gripper_joint_ids = {
            joint_id
            for control in self.robot.gripper_controls.values()
            for joint_id in control.open_targets
        }
        self._action_joint_ids = tuple(
            joint_id for joint_id in self._joint_ids
            if joint_id not in gripper_joint_ids
            and bool(self.runtime.get_joint_meta(joint_id).get("motorized", True))
        )
        self._gripper_action_ids = tuple(self.robot.gripper_controls)
        self._action_ids = (*self._action_joint_ids, *self._gripper_action_ids)
        self.joint_ids_by_robot = dict(
            {robot.name: self._joint_ids} if robot_joint_ids is None else robot_joint_ids
        )
        if not self.joint_ids_by_robot:
            raise ValueError("At least one robot action group is required")
        grouped_joints = [joint_id for group in self.joint_ids_by_robot.values() for joint_id in group]
        if len(grouped_joints) != len(set(grouped_joints)) or set(grouped_joints) != set(self._joint_ids):
            raise ValueError("Robot joint groups must partition the runtime joints")
        if any(not isinstance(robot_id, str) or not robot_id for robot_id in self.joint_ids_by_robot):
            raise ValueError("Robot IDs must be non-empty strings")
        self.action_ids_by_robot: dict[str, tuple[str, ...]] = {}
        for robot_id, joint_ids in self.joint_ids_by_robot.items():
            grippers = tuple(
                control_id for control_id, control in self.robot.gripper_controls.items()
                if set(control.open_targets).issubset(joint_ids)
            )
            self.action_ids_by_robot[robot_id] = (
                *(joint_id for joint_id in self._action_joint_ids if joint_id in joint_ids),
                *grippers,
            )
        grouped_actions = [action_id for group in self.action_ids_by_robot.values() for action_id in group]
        if len(grouped_actions) != len(set(grouped_actions)) or set(grouped_actions) != set(self._action_ids):
            raise ValueError("Each logical action, including grippers, must belong to exactly one robot")
        self._action_indices_by_robot = {
            robot_id: np.asarray([self._action_ids.index(action_id) for action_id in action_ids], dtype=int)
            for robot_id, action_ids in self.action_ids_by_robot.items()
        }
        arm_action_limit = (
            self.gym_config.joint_delta_limit
            if self.gym_config.joint_action_space == "delta_joint"
            else 1.0
        )
        self._flat_action_space = spaces.Box(
            low=np.asarray(
                [-arm_action_limit] * len(self._action_joint_ids)
                + [-1.0] * len(self._gripper_action_ids),
                dtype=np.float32,
            ),
            high=np.asarray(
                [arm_action_limit] * len(self._action_joint_ids)
                + [1.0] * len(self._gripper_action_ids),
                dtype=np.float32,
            ),
            dtype=np.float32,
        )
        self.action_space = spaces.Dict([
            (robot_id, spaces.Box(
                low=self._flat_action_space.low[indices],
                high=self._flat_action_space.high[indices], dtype=np.float32,
            ))
            for robot_id, indices in self._action_indices_by_robot.items()
        ])
        observation_spaces: dict[str, spaces.Space[Any]] = {
            "joint_position": spaces.Box(
                low=np.full(len(self._joint_ids), -np.inf, dtype=np.float32),
                high=np.full(len(self._joint_ids), np.inf, dtype=np.float32),
                dtype=np.float32,
            ),
            "joint_velocity": spaces.Box(
                low=np.full(len(self._joint_ids), -np.inf, dtype=np.float32),
                high=np.full(len(self._joint_ids), np.inf, dtype=np.float32),
                dtype=np.float32,
            ),
            "joint_effort": spaces.Box(
                low=-self._joint_effort_limits(),
                high=self._joint_effort_limits(),
                dtype=np.float32,
            ),
        }
        if self._visual_camera_ids:
            camera_spaces: dict[str, spaces.Space[Any]] = {}

            for camera_id in self._visual_camera_ids:
                width, height = self._camera_specs[camera_id].resolution
                camera_spaces[camera_id] = spaces.Box(
                    low=0, high=255, shape=(height, width, 3), dtype=np.uint8
                )
            observation_spaces["camera_rgb"] = spaces.Dict(camera_spaces)
        if self._depth_camera_ids:
            depth_spaces: dict[str, spaces.Space[Any]] = {}
            for camera_id in self._depth_camera_ids:
                spec = self._camera_specs[camera_id]
                width, height = spec.resolution
                depth_spaces[camera_id] = spaces.Box(
                    low=spec.near_m, high=spec.far_m, shape=(height, width), dtype=np.float32,
                )
            observation_spaces["camera_depth"] = spaces.Dict(depth_spaces)
        self.observation_space = spaces.Dict(observation_spaces)

        self._restore_initial_state()

    @property
    def robot_ids(self) -> tuple[str, ...]:
        """Return robot instance IDs in declaration order."""
        return tuple(self.joint_ids_by_robot)

    @property
    def joint_ids(self) -> tuple[str, ...]:
        """Return the stable physical-joint order used by observations."""
        return self._joint_ids

    @property
    def action_ids(self) -> tuple[str, ...]:
        """Return arm joints followed by logical gripper controls."""
        return self._action_ids

    @property
    def joint_coordinate_types(self) -> tuple[str, ...]:
        """Return angular or linear coordinate types in physical-joint order."""
        return tuple(
            str(self.runtime.get_joint_meta(joint_id)["coordinate_type"])
            for joint_id in self._joint_ids
        )

    @property
    def physics_steps_per_action(self) -> int:
        """Return the number of physics ticks held for each Gym action."""
        return self._physics_steps_per_action

    @property
    def control_timestep(self) -> float:
        """Return the duration that each action is held in simulation time."""
        return self.gym_config.control_timestep

    @property
    def timestep_info(self) -> dict[str, float]:
        """Return the active physics and control timesteps in seconds."""
        return {
            "physics_timestep": self.runtime.timestep,
            "control_timestep": self.gym_config.control_timestep,
            "physics_freq_hz": 1.0 / self.runtime.timestep,
            "control_freq_hz": 1.0 / self.gym_config.control_timestep,
        }

    @property
    def joint_states(self) -> dict[str, JointState]:
        """Return native joint state observations keyed by stable joint ID."""
        return self.runtime.joint_states

    def _joint_limits(self) -> tuple[np.ndarray, np.ndarray]:
        """Return serialized lower and upper target limits in joint-array order."""
        lower = np.asarray(
            [self.target_range(joint_id)[0] for joint_id in self._joint_ids],
            dtype=np.float32,
        )
        upper = np.asarray(
            [self.target_range(joint_id)[1] for joint_id in self._joint_ids],
            dtype=np.float32,
        )
        return lower, upper

    def _joint_effort_limits(self) -> np.ndarray:
        """Return serialized torque-or-force limits in physical-joint order."""
        return np.asarray(
            [self.runtime.get_joint_meta(joint_id)["max_effort"] for joint_id in self._joint_ids],
            dtype=np.float32,
        )

    def _restore_initial_state(self) -> None:
        """Reset native state and restore the validated initial pose and targets."""
        self.runtime.reset()
        self.runtime.set_joint_pose(self.initial_pose.positions_rad)
        self.runtime.set_targets({
            joint_id: position for joint_id, position in self.initial_pose.positions_rad.items()
            if joint_id in self._action_joint_ids
        })

    def _create_runtime(self, sim_config: SimulationConfig) -> BaseRuntime:
        """Create the robot-only runtime used by the base environment.

        Task environments override this hook to create a runtime from a full
        scene description rather than from the robot alone.
        """
        self.engine.serialize_robot(self.robot)
        runtime = self.engine.create_runtime(sim_config)
        return runtime

    def target_range(self, joint_id: str) -> tuple[float, float]:
        """Return physical position limits in radians or metres by joint type."""
        meta = self.runtime.get_joint_meta(joint_id)
        return float(meta["position_min"]), float(meta["position_max"])

    def action_to_targets(self, action: RobotAction) -> dict[str, float]:
        """Expand bounded arm and gripper actions into physical joint targets."""
        grouped = self._validated_action(action)
        bounded = np.empty(len(self._action_ids), dtype=np.float32)
        for robot_id, indices in self._action_indices_by_robot.items():
            bounded[indices] = grouped[robot_id]
        targets: dict[str, float] = {}
        for index, joint_id in enumerate(self._action_joint_ids):
            lower, upper = self.target_range(joint_id)
            joint_action = float(bounded[index])
            if self.gym_config.joint_action_space == "delta_joint":
                current_position = self.runtime.get_joint_state(joint_id).position
                targets[joint_id] = max(lower, min(upper, current_position + joint_action))
            else:
                fraction = (joint_action + 1.0) * 0.5
                targets[joint_id] = lower + fraction * (upper - lower)
        offset = len(self._action_joint_ids)
        for index, gripper_id in enumerate(self._gripper_action_ids):
            grip = (float(bounded[offset + index]) + 1.0) * 0.5
            targets.update(self.robot.gripper_controls[gripper_id].targets(grip))
        return targets

    def targets_to_action(self, targets: Mapping[str, float]) -> dict[str, np.ndarray]:
        """Collapse physical joint targets into bounded vectors keyed by robot ID."""
        values: list[float] = []
        for joint_id in self._action_joint_ids:
            lower, upper = self.target_range(joint_id)
            target = max(lower, min(upper, float(targets[joint_id])))
            if self.gym_config.joint_action_space == "delta_joint":
                current_position = self.runtime.get_joint_state(joint_id).position
                limit = self.gym_config.joint_delta_limit
                values.append(max(-limit, min(limit, target - current_position)))
            else:
                values.append(2.0 * (target - lower) / (upper - lower) - 1.0)
        for gripper_id in self._gripper_action_ids:
            control = self.robot.gripper_controls[gripper_id]
            fractions = []
            for joint_id, open_target in control.open_targets.items():
                closed_target = control.closed_targets[joint_id]
                distance = closed_target - open_target
                if abs(distance) > 1.0e-12:
                    fractions.append((float(targets[joint_id]) - open_target) / distance)
            grip = max(0.0, min(1.0, sum(fractions) / len(fractions)))
            values.append(2.0 * grip - 1.0)
        flat = np.asarray(values, dtype=np.float32)
        return {robot_id: flat[indices] for robot_id, indices in self._action_indices_by_robot.items()}

    def _validated_action(self, action: RobotAction) -> dict[str, np.ndarray]:
        """Validate every robot action before applying any simulation changes."""
        if not isinstance(action, Mapping) or set(action) != set(self.action_space.spaces):
            raise ValueError(f"Action must be a mapping with robot IDs {tuple(self.action_space.spaces)}")
        bounded = {}
        for robot_id, space in self.action_space.spaces.items():
            values = np.asarray(action[robot_id], dtype=np.float32)
            if values.shape != space.shape:
                raise ValueError(f"Robot '{robot_id}' expected action shape {space.shape}, got {values.shape}")
            if not np.all(np.isfinite(values)):
                raise ValueError(f"Robot '{robot_id}' action values must be finite")
            bounded[robot_id] = np.clip(values, space.low, space.high)
        return bounded

    def observe(self) -> dict[str, np.ndarray]:
        """Return the engine-neutral numerical observation in stable joint order."""
        states = [self.runtime.get_joint_state(joint_id) for joint_id in self._joint_ids]
        positions = np.asarray([state.position for state in states], dtype=np.float32)
        velocities = np.asarray([state.velocity for state in states], dtype=np.float32)
        efforts = np.asarray([state.effort for state in states], dtype=np.float32)
        observation: dict[str, Any] = {
            "joint_position": positions,
            "joint_velocity": velocities,
            "joint_effort": efforts,
        }
        if self._visual_camera_ids:
            frames = self._capture_visual_frames()
            observation["camera_rgb"] = {
                camera_id: frames[camera_id].rgb for camera_id in self._visual_camera_ids
            }
            if self._depth_camera_ids:
                depth_observations: dict[str, np.ndarray] = {}
                for camera_id in self._depth_camera_ids:
                    depth_m = frames[camera_id].depth_m
                    if depth_m is None:
                        raise RuntimeError(
                            f"Camera '{camera_id}' is configured for depth but returned no depth frame"
                        )
                    depth_observations[camera_id] = depth_m
                observation["camera_depth"] = depth_observations

        return observation

    def _reset_camera_frames(self) -> None:
        """Discard captured images after any simulation-state mutation."""
        self._camera_frames.clear()
        self._camera_frame_time = None

    def _capture_visual_frames(self) -> dict[str, CameraFrame]:
        """Capture each requested camera once for the current control state."""
        if self._camera_frame_time != self.runtime.time:
            self._camera_frames.clear()
            self._camera_frame_time = self.runtime.time
        for camera_id in self._visual_camera_ids:
            if camera_id not in self._camera_frames:
                self._camera_frames[camera_id] = self.runtime.capture_camera(camera_id)
        return {camera_id: self._camera_frames[camera_id] for camera_id in self._visual_camera_ids}

    def camera_frame(self, camera_id: str) -> np.ndarray:
        """Return the current RGB frame for a declared camera ID."""
        if not self.gym_config.enable_visual:
            raise RuntimeError("camera_frame requires RobotGymnasiumConfig(enable_visual=True)")
        if camera_id not in self.runtime.camera_ids:
            raise KeyError(f"Unknown camera ID: {camera_id}")
        if self._camera_frame_time != self.runtime.time:
            self._camera_frames.clear()
            self._camera_frame_time = self.runtime.time
        if camera_id not in self._camera_frames:
            self._camera_frames[camera_id] = self.runtime.capture_camera(camera_id)
        return self._camera_frames[camera_id].rgb

    # === Subclass hooks ===
    def on_reset(self, options: Mapping[str, Any] | None) -> None:
        """Apply subclass-specific reset behavior after the robot is restored."""
        del options

    def before_step(
        self,
        action: RobotAction,
        targets_rad: Mapping[str, float],
    ) -> None:
        """Perform subclass work immediately before one control interval."""
        del action, targets_rad

    def after_step(self) -> None:
        """Perform subclass work immediately after one control interval."""

    def compute_reward(
        self,
        observation: Mapping[str, np.ndarray],
        action: RobotAction,
    ) -> float:
        """Return the reward for the completed control interval.

        The default environment is task-neutral and therefore always returns
        zero. Subclasses should derive rewards from the post-step observation.
        """
        del observation, action
        return 0.0

    def is_terminated(self, observation: Mapping[str, np.ndarray]) -> bool:
        """Return whether the subclass-defined terminal condition is met."""
        del observation
        return False

    def is_truncated(self, observation: Mapping[str, np.ndarray]) -> bool:
        """Return whether a subclass-defined truncation condition is met."""
        del observation
        return False

    def get_task_info(
        self,
        observation: Mapping[str, np.ndarray],
        action: RobotAction | None,
    ) -> Mapping[str, Any]:
        """Return task metadata to merge into the standard Gymnasium info."""
        del observation, action
        return {}

    # === Gymnasium API ===
    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[dict[str, np.ndarray], dict[str, Any]]:
        """Restore the initial robot state and return the first observation."""
        super().reset(seed=seed)
        self._restore_initial_state()
        self._reset_camera_frames()
        self.on_reset(options)
        observation = self.observe()
        return observation, self._info(observation, action=None)

    def step(
        self,
        action: RobotAction,
    ) -> tuple[dict[str, np.ndarray], float, bool, bool, dict[str, Any]]:
        """Hold one bounded target action for a complete control interval."""

        # Action validation and conversion to clamped physical targets.
        bounded_action = self._validated_action(action)
        targets_rad = self.action_to_targets(bounded_action)
        self.before_step(bounded_action, targets_rad)

        # Advance the runtime for the configured number of physics steps
        self.runtime.set_targets(targets_rad)
        self.runtime.step(self._physics_steps_per_action)
        self._reset_camera_frames()

        self.after_step()
        observation = self.observe()
        reward = float(self.compute_reward(observation, bounded_action))
        if not math.isfinite(reward):
            raise ValueError("compute_reward must return a finite value")
        terminated = bool(self.is_terminated(observation))
        time_limit_reached = bool(
            self.gym_config.max_episode_time_sec is not None
            and self.runtime.time
            >= self.gym_config.max_episode_time_sec - 1.0e-9
        )
        truncated = bool(time_limit_reached or self.is_truncated(observation))
        return observation, reward, terminated, truncated, self._info(
            observation, action=bounded_action
        )

    def _info(
        self,
        observation: Mapping[str, np.ndarray],
        *,
        action: RobotAction | None,
    ) -> dict[str, Any]:
        """Return non-numerical metadata accompanying Gym observations."""
        info = {
            "time_sec": self.runtime.time,
            "simulation_device": self.sim_config.simulation_device,
            "joint_ids": self.joint_ids,
            "joint_coordinate_types": self.joint_coordinate_types,
            "action_ids": self.action_ids,
            "robot_ids": tuple(self.joint_ids_by_robot),
            "joint_ids_by_robot": dict(self.joint_ids_by_robot),
            "action_ids_by_robot": dict(self.action_ids_by_robot),
            "physics_steps_per_action": self.physics_steps_per_action,
        }
        task_info = dict(self.get_task_info(observation, action))
        duplicate_keys = set(info).intersection(task_info)
        if duplicate_keys:
            duplicate_labels = ", ".join(sorted(duplicate_keys))
            raise ValueError(
                "get_task_info cannot replace standard info keys: "
                f"{duplicate_labels}"
            )
        info.update(task_info)
        return info

    def render(self) -> np.ndarray | None:
        """Return the first visual camera frame when visual rendering is enabled."""
        if not self._visual_camera_ids:
            return None
        return self.camera_frame(self._visual_camera_ids[0])

    def close(self) -> None:
        """Release native engine resources."""
        self.engine.close()

    def __enter__(self) -> "RobotGymnasium":
        """Return this environment as a context manager."""
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        """Close native resources when leaving a context block."""
        self.close()
