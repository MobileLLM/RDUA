"""Abstract runtime contract shared by MuJoCo and SAPIEN."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
import time
from typing import Literal, Mapping

import numpy as np


@dataclass(frozen=True)
class PoseState:
    """World pose using metres and a scalar-first quaternion."""

    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]


@dataclass(frozen=True)
class BodyState:
    """Engine-neutral state of one workspace rigid body."""

    pose: PoseState
    linear_velocity_m_s: tuple[float, float, float]
    angular_velocity_rad_s: tuple[float, float, float]
    is_static: bool


@dataclass(frozen=True)
class ArticulationJointState:
    """Engine-neutral state of one passive workspace joint."""

    position_rad: float
    velocity_rad_s: float


@dataclass(frozen=True)
class ContactState:
    """One normalized contact; depth is None when the backend cannot provide it."""

    entity_a: str
    entity_b: str
    body_a: str | None
    body_b: str | None
    depth_m: float | None


@dataclass(frozen=True)
class CameraFrame:
    """RGB and axial metric depth with optional capture-time optical calibration.

    Optical coordinates use x right, y down and z forward; camera_to_world maps
    them into the simulation world. Depth outside the open near/far interval
    is invalid for projection. Pixel centres have integer image coordinates.
    """

    camera_id: str
    time_sec: float
    rgb: np.ndarray
    depth_m: np.ndarray | None = None
    intrinsics: np.ndarray | None = None
    camera_to_world: np.ndarray | None = None
    near_m: float = 0.0
    far_m: float = float("inf")


class RenderingUnavailableError(RuntimeError):
    """Raised when a caller requests capture from a physics-only runtime."""


def validate_simulation_device(device: str) -> None:
    """Accept CPU or an explicit CUDA ordinal without importing a backend."""
    if device == "cpu":
        return
    if (not isinstance(device, str) or not device.startswith("cuda:")
            or not device[5:].isascii() or not device[5:].isdigit()):
        raise ValueError("simulation_device must be 'cpu' or 'cuda:N' (for example 'cuda:0')")


@dataclass(frozen=True)
class SimulationConfig:
    """Runtime settings shared by MuJoCo and SAPIEN simulations."""

    headless: bool = True
    timestep: float = 1.0 / 1000.0
    gravity: tuple[float, float, float] = (0.0, 0.0, -9.81)
    friction: tuple[float, float, float] = (1.0, 0.05, 0.01)
    torque_kp: float = 7.5
    torque_kd: float = 0.35
    graphics: bool | None = None
    interactive_render_fps: float = 60.0
    simulation_device: str = "cpu"
    cuda_max_contacts: int = 4096
    cuda_max_constraints: int = 16384
    mujoco_cone: Literal["pyramidal", "elliptic"] = "elliptic"
    mujoco_impratio: float = 10.0

    def __post_init__(self) -> None:
        """Validate shared simulation, control, and interactive-render settings."""
        validate_simulation_device(self.simulation_device)
        if self.mujoco_cone not in {"pyramidal", "elliptic"}:
            raise ValueError("mujoco_cone must be 'pyramidal' or 'elliptic'")
        if not math.isfinite(self.mujoco_impratio) or self.mujoco_impratio <= 0.0:
            raise ValueError("mujoco_impratio must be finite and positive")
        for name in ("cuda_max_contacts", "cuda_max_constraints"):
            value = getattr(self, name)
            if type(value) is not int or value < 1:
                raise ValueError(f"{name} must be a positive integer")
        if self.timestep <= 0.0:
            raise ValueError("Simulation timestep must be positive")
        if self.torque_kp < 0.0 or self.torque_kd < 0.0:
            raise ValueError("Controller gains must be non-negative")
        if self.interactive_render_fps <= 0.0:
            raise ValueError("interactive_render_fps must be positive")


@dataclass(frozen=True)
class JointState:
    """Observed SI state of one angular or linear single-DoF joint."""

    position: float
    velocity: float
    effort: float
    coordinate_type: str

    @property
    def position_rad(self) -> float:
        """Provide the former angular-only position name for compatibility."""
        return self.position

    @property
    def velocity_rad_s(self) -> float:
        """Provide the former angular-only velocity name for compatibility."""
        return self.velocity

    @property
    def torque_nm(self) -> float:
        """Provide the former torque-only effort name for compatibility."""
        return self.effort

    def as_dict(self) -> dict[str, float]:
        """Return a JSON-compatible representation for observations."""
        return {
            "position": self.position,
            "velocity": self.velocity,
            "effort": self.effort,
        }


class BaseRuntime(ABC):
    def __init__(self, timestep: float) -> None:
        """Initialize engine-neutral runtime state shared by all backends."""
        self._time = 0.0
        self._timestep = float(timestep)
        self._next_interactive_tick_time: float | None = None
        self._joint_qpos_addr: dict[str, int] = {}
        self._joint_qvel_addr: dict[str, int] = {}
        self._actuator_ctrl_addr: dict[str, int] = {}

    # ==== Simulation Clock ====

    def _advance_clock(self) -> None:
        """Advance elapsed simulation time by one physics timestep."""
        self._time += self._timestep

    def _reset_clock(self) -> None:
        """Reset elapsed simulation time without changing the timestep."""
        self._time = 0.0
        self._next_interactive_tick_time = None

    def _delay_viewer(self, viewer_active: bool, *, steps: int = 1) -> None:
        """Prevent an active interactive viewer from advancing faster than real time."""
        if not viewer_active:
            self._next_interactive_tick_time = None
            return
        now = time.perf_counter()
        if self._next_interactive_tick_time is None:
            self._next_interactive_tick_time = now
        self._next_interactive_tick_time += steps * self._timestep
        delay = self._next_interactive_tick_time - now
        if delay > 0.0:
            time.sleep(delay)
        else:
            self._next_interactive_tick_time = now

    # ==== Control Methods ====

    def clamp_target(self, joint_id: str, target: float) -> float:
        """Clamp a requested joint target to its serialized coordinate limits."""
        meta = self.get_joint_meta(joint_id)
        return max(
            float(meta.get("position_min", -3.141592653589793)),
            min(float(meta.get("position_max", 3.141592653589793)), float(target)),
        )

    def clamp_effort(self, joint_id: str, effort: float) -> float:
        """Clamp requested torque or force to the joint's effort limit."""
        limit = float(self.get_joint_meta(joint_id).get("max_effort", 12.0))
        return max(-limit, min(limit, float(effort)))

    def clamp_torque(self, joint_id: str, torque_nm: float) -> float:
        """Clamp an effort through the former torque-only API."""
        return self.clamp_effort(joint_id, torque_nm)

    def get_joint_meta(self, joint_id: str) -> dict[str, object]:
        """Return serialized limits and controller metadata for one joint."""
        try:
            return dict(self.artifacts.joint_control_meta[joint_id])
        except KeyError:
            raise KeyError(f"Unknown joint id: {joint_id}") from None

    def _initialize_control_state(self, joint_ids: list[str]) -> None:
        """Initialize engine-neutral command state for all controllable joints."""
        self._last_targets = {joint_id: 0.0 for joint_id in joint_ids}
        self._last_torques = {joint_id: 0.0 for joint_id in joint_ids}
        self._control_mode = {joint_id: "target" for joint_id in joint_ids}

    def _control_address(self, joint_id: str) -> int:
        """Return the torque-command address for one controllable joint."""
        try:
            return self._actuator_ctrl_addr[joint_id]
        except KeyError:
            raise KeyError(f"Unknown actuator joint id: {joint_id}") from None

    def set_target(self, joint_id: str, target: float) -> None:
        """Store a position target for generalized-effort control."""
        self._control_address(joint_id)
        self._store_target_command(joint_id, target)

    def set_effort(self, joint_id: str, effort: float) -> None:
        """Store an explicit torque or force command for one physical joint."""
        self._control_address(joint_id)
        self._store_effort_command(joint_id, effort)

    def set_torque(self, joint_id: str, torque_nm: float) -> None:
        """Store effort through the former torque-only API."""
        self.set_effort(joint_id, torque_nm)

    def _store_target_command(self, joint_id: str, target_rad: float) -> None:
        """Store one clamped position command and select PD target control."""
        self._last_targets[joint_id] = self.clamp_target(joint_id, target_rad)
        self._control_mode[joint_id] = "target"

    def _store_effort_command(self, joint_id: str, effort: float) -> None:
        """Store one clamped direct generalized-effort command."""
        self._last_torques[joint_id] = self.clamp_effort(joint_id, effort)
        self._control_mode[joint_id] = "torque"

    def _control_torque(
        self,
        joint_id: str,
        position: float,
        velocity: float,
    ) -> float:
        """Return the shared direct or PD torque command for one joint."""

        # If the joint is in torque mode, return the last clamped torque command.
        if self._control_mode[joint_id] == "torque":
            return self._last_torques[joint_id]

        # Otherwise, compute a PD torque command from the last clamped target.
        meta = self.get_joint_meta(joint_id)
        kp = float(meta.get("kp", self.config.torque_kp))
        kd = float(meta.get("kd", self.config.torque_kd))
        error = self._last_targets[joint_id] - position
        effort = self.clamp_effort(joint_id, kp * error - kd * velocity)
        self._last_torques[joint_id] = effort
        return effort

    def _reset_control_outputs(self) -> None:
        """Clear stale PD torques while retaining explicit torque commands."""
        for joint_id, mode in self._control_mode.items():
            if mode == "target":
                self._last_torques[joint_id] = 0.0

    @property
    def joint_ids(self) -> list[str]:
        """Return controllable joint IDs in serialized order."""
        return list(self._joint_qpos_addr)

    @property
    def time(self) -> float:
        """Return elapsed simulation time in seconds."""
        return self._time

    @property
    def timestep(self) -> float:
        """Return the active simulation time step in seconds."""
        return self._timestep

    def set_targets(self, targets: Mapping[str, float]) -> None:
        """Store physical-coordinate targets for all supplied joints."""
        for joint_id, target in targets.items():
            self.set_target(joint_id, float(target))

    def set_efforts(self, efforts: Mapping[str, float]) -> None:
        """Store explicit generalized-effort commands for supplied joints."""
        for joint_id, effort in efforts.items():
            self.set_effort(joint_id, float(effort))

    def set_torques(self, torques_nm: Mapping[str, float]) -> None:
        """Store efforts through the former torque-only API."""
        self.set_efforts(torques_nm)

    def entity_pose(self, entity_id: str, *, link_id: str | None = None) -> PoseState:
        """Return the world pose of a stable workspace entity or link."""
        raise NotImplementedError("This runtime does not expose task scene poses")

    def robot_link_pose(self, link_id: str) -> PoseState:
        """Return the world pose of one physical robot link."""
        raise NotImplementedError("This runtime does not expose robot link poses")

    def body_state(self, entity_id: str) -> BodyState:
        """Return pose and velocity state for a workspace rigid body."""
        raise NotImplementedError("This runtime does not expose task body state")

    def articulation_joint_state(
        self, articulation_id: str, joint_id: str
    ) -> ArticulationJointState:
        """Return state for a stable workspace articulation joint ID."""
        raise NotImplementedError("This runtime does not expose task articulations")

    def contacts(self) -> tuple[ContactState, ...]:
        """Return normalized contacts for the current physics state."""
        raise NotImplementedError("This runtime does not expose task contacts")

    def entities_in_contact(self, entity_a: str, entity_b: str) -> bool:
        """Return whether two stable entity IDs have at least one contact."""
        expected = frozenset((entity_a, entity_b))
        return any(
            frozenset((contact.entity_a, contact.entity_b)) == expected
            for contact in self.contacts()
        )

    def set_entity_pose(self, entity_id: str, pose: PoseState) -> None:
        """Set a free workspace body's pose and clear its velocities."""
        raise NotImplementedError("This runtime does not support task pose resets")

    def set_articulation_joint_positions(
        self, articulation_id: str, positions_rad: Mapping[str, float]
    ) -> None:
        """Set passive workspace joints and clear their velocities."""
        raise NotImplementedError("This runtime does not support articulation resets")

    @property
    def joint_states(self) -> dict[str, JointState]:
        """Return observed states keyed by stable robot joint ID."""
        return {
            joint_id: self.get_joint_state(joint_id)
            for joint_id in self.joint_ids
        }

    @abstractmethod
    def get_joint_state(self, joint_id: str) -> JointState:
        """Return the observed state for one joint ID."""
        ...

    @abstractmethod
    def set_joint_pose(self, targets_rad: Mapping[str, float]) -> None:
        """Set selected joint angles directly without applying control dynamics."""
        ...

    @property
    def camera_ids(self) -> tuple[str, ...]:
        """Return public task-camera IDs available to this runtime."""
        return ()

    def capture_camera(self, camera_id: str) -> CameraFrame:
        """Capture configured camera modalities or report unavailable rendering."""
        del camera_id
        raise RenderingUnavailableError("Camera capture requires SimulationConfig(graphics=True)")

    @abstractmethod
    def step(self, steps: int = 1) -> None: ...

    @abstractmethod
    def reset(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...
