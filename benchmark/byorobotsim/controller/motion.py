"""Execute standard motion commands once per observation, without stepping physics."""

from __future__ import annotations

from abc import abstractmethod
from collections.abc import Iterator, Mapping
import math
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .base import BaseController
from .commands import Feedback, Gripper, Hold, JointTargets, MotionCommand, MoveJoints, MoveTo, Settle
from .planner import Planner


class MotionController(BaseController):
    """Execute a subclass's motion program with one action per control tick."""

    def __init__(
        self,
        context: Mapping[str, Any],
        planner: Planner,
        *,
        feedback: Feedback | None = None,
    ) -> None:
        """Keep command execution state and copies of static action metadata."""
        super().__init__(context)
        self.planner = planner
        self.dt = float(context["control_timestep"])
        if not np.isfinite(self.dt) or self.dt <= 0:
            raise ValueError("control_timestep must be finite and positive")
        self.sequence: Iterator[MotionCommand] | None = None
        self.active: Iterator[JointTargets] = iter(())
        self.targets: dict[str, float] = {}
        self.grippers = {name: 0.0 for name in context.get("planning", {}).get("grippers", {})}
        self.integral: dict[str, float] = {}
        self.feedback = feedback or Feedback()
        self.finished = False

    @abstractmethod
    def program(self) -> Iterator[MotionCommand]:
        """Yield task commands after observations initialize the planner and targets."""
        raise NotImplementedError

    def move_to(
        self,
        position: np.ndarray,
        quaternion: np.ndarray | None = None,
        *,
        seconds: float = 1.0,
        motion: str = "planned",
    ) -> MoveTo:
        """Create a planned or straight tool movement in world coordinates."""
        return MoveTo(np.asarray(position, dtype=float), quaternion, seconds, motion)

    def move_joints(
        self, targets: Mapping[str, float], *, seconds: float, planned: bool = False
    ) -> MoveJoints:
        """Create a smooth physical-joint movement."""
        return MoveJoints(dict(targets), seconds, planned)

    def hold(self, seconds: float, *, grippers: Mapping[str, float] | None = None) -> Hold:
        """Create a timed hold with optional logical gripper targets."""
        return Hold(seconds, dict(grippers or {}))

    def settle(
        self,
        *,
        position_tolerance: float | Mapping[str, float] = 0.015,
        velocity_tolerance: float | Mapping[str, float] = 0.03,
        stable_seconds: float = 0.3,
        timeout_seconds: float | None = None,
    ) -> Settle:
        """Wait for stable arm convergence, optionally raising TimeoutError.

        Positive tolerances may be scalars or mappings for every configured joint,
        using radians/metres and radians/metres per second. Keep the current arm
        targets and gripper state; timeout_seconds=None waits without a time limit.
        """
        position = dict(position_tolerance) if isinstance(position_tolerance, Mapping) else position_tolerance
        velocity = dict(velocity_tolerance) if isinstance(velocity_tolerance, Mapping) else velocity_tolerance
        return Settle(position, velocity, stable_seconds, timeout_seconds)

    def open(self, gripper: str = "gripper", *, seconds: float = 1.0) -> Gripper:
        """Open one logical gripper while maintaining the arm pose."""
        return Gripper(gripper, 0.0, seconds)

    def close(self, gripper: str = "gripper", *, seconds: float = 1.0) -> Gripper:
        """Close one logical gripper while maintaining the arm pose."""
        return Gripper(gripper, 1.0, seconds)

    def track(
        self,
        targets: Mapping[str, float],
        *,
        grippers: Mapping[str, float] | None = None,
        feedback: Feedback | None = None,
    ) -> JointTargets:
        """Create one tick of targets for feedback-driven contact trajectories."""
        return JointTargets(dict(targets), dict(grippers or {}), feedback or self.feedback)

    def _steps(self, seconds: float) -> int:
        """Convert a finite positive simulation duration into control intervals."""
        if not np.isfinite(seconds) or seconds <= 0:
            raise ValueError("Motion duration must be finite and positive")
        return max(1, math.ceil(seconds / self.dt))

    def _fractions(self, seconds: float) -> np.ndarray:
        """Include the target even when a movement lasts only one interval."""
        count = self._steps(seconds)
        return np.ones(1) if count == 1 else np.linspace(0.0, 1.0, count)

    def _expand(self, command: MotionCommand) -> Iterator[JointTargets]:
        """Expand one standard command into an observation-resumable target stream."""
        if isinstance(command, JointTargets):
            yield command
        elif isinstance(command, Settle):
            targets = dict(self.targets)
            if not targets:
                raise ValueError("Settling requires at least one configured joint")

            def tolerances(value: float | Mapping[str, float], name: str) -> dict[str, float]:
                """Resolve finite positive tolerances for exactly the configured joints."""
                if isinstance(value, Mapping):
                    if set(value) != set(targets):
                        raise ValueError(f"{name} must specify every configured joint")
                    limits = {joint: float(value[joint]) for joint in targets}
                else:
                    limits = dict.fromkeys(targets, float(value))
                if any(not math.isfinite(limit) or limit <= 0 for limit in limits.values()):
                    raise ValueError(f"{name} must be finite and positive")
                return limits

            position = tolerances(command.position_tolerance, "position_tolerance")
            velocity = tolerances(command.velocity_tolerance, "velocity_tolerance")
            if not math.isfinite(command.stable_seconds) or command.stable_seconds <= 0:
                raise ValueError("stable_seconds must be finite and positive")
            timeout_steps = None if command.timeout_seconds is None else self._steps(command.timeout_seconds)
            stable, steps = 0.0, 0
            while stable < command.stable_seconds:
                if timeout_steps is not None and steps >= timeout_steps:
                    raise TimeoutError(f"Arm did not settle within {command.timeout_seconds} seconds")
                measured = self.planner.joint_positions()
                speeds = self.planner.joint_velocities()
                converged = all(
                    abs(measured[joint] - goal) < position[joint] and abs(speeds[joint]) < velocity[joint]
                    for joint, goal in targets.items()
                )
                stable = stable + self.dt if converged else 0.0
                steps += 1
                yield self.track(targets)
        elif isinstance(command, (Hold, Gripper)):
            grippers = command.grippers if isinstance(command, Hold) else {command.name: command.closure}
            for _ in range(self._steps(command.seconds)):
                yield self.track(self.targets, grippers=grippers)
        elif isinstance(command, MoveJoints):
            if not set(command.targets).issubset(self.targets):
                raise ValueError("Motion target contains an unconfigured joint")
            targets = {**self.targets, **command.targets}
            waypoints = self.planner.plan_joints(targets) if command.planned else [targets]
            for waypoint in waypoints:
                start = dict(self.targets)
                for fraction in self._fractions(command.seconds / len(waypoints)):
                    smooth = fraction * fraction * (3.0 - 2.0 * fraction)
                    targets = {
                        joint: start[joint] + smooth * (value - start[joint])
                        for joint, value in waypoint.items()
                    }
                    yield self.track(targets, grippers=command.grippers)
        elif isinstance(command, MoveTo):
            if command.motion == "planned":
                targets = self.planner.inverse_kinematics(command.position, command.quaternion)
                yield from self._expand(MoveJoints(targets, command.seconds, planned=True))
            elif command.motion == "linear":
                position, quaternion = self.planner.forward_kinematics(self.targets)
                rotations = None
                if command.quaternion is not None:
                    rotations = Slerp(
                        [0.0, 1.0], Rotation.from_quat([quaternion, command.quaternion], scalar_first=True)
                    )
                for fraction in self._fractions(command.seconds):
                    smooth = fraction * fraction * (3.0 - 2.0 * fraction)
                    orientation = None if rotations is None else rotations(smooth).as_quat(scalar_first=True)
                    target = position + smooth * (command.position - position)
                    targets = self.planner.inverse_kinematics(target, orientation)
                    if not self.planner.is_collision_free(targets):
                        raise RuntimeError("Linear tool movement violates the configured contact constraints")
                    yield self.track(targets)
            else:
                raise ValueError(f"Unknown motion mode: {command.motion}")
        else:
            raise TypeError(f"Expected a motion command, received {type(command).__name__}")

    def _action(self, command: JointTargets) -> dict[str, np.ndarray]:
        """Apply shared integral, gravity, and velocity tracking to physical targets."""
        if not set(command.targets).issubset(self.targets):
            raise ValueError("Motion target contains an unconfigured joint")
        if not set(command.grippers).issubset(self.grippers):
            raise ValueError("Motion target contains an unknown gripper")
        joints = tuple(self.targets)
        goal = np.asarray([command.targets.get(joint, self.targets[joint]) for joint in joints], dtype=float)
        previous = np.asarray([self.targets[joint] for joint in joints])
        velocity = (goal - previous) / self.dt
        measured = self.planner.joint_positions()
        error = goal - np.asarray([measured[joint] for joint in joints])
        feedback = command.feedback
        integral = np.asarray([self.integral.get(joint, 0.0) for joint in joints])
        integral = np.clip(
            integral + feedback.integral_gain * self.dt * error,
            -feedback.integral_limit,
            feedback.integral_limit,
        )
        self.integral.update(zip(joints, map(float, integral)))
        gains = self.context.get("planning", {}).get("controller_gains", {"kp": 1.0, "kd": 0.0})
        if (feedback.gravity or feedback.velocity_feedforward) and gains["kp"] <= 0:
            raise ValueError("Feedforward compensation requires a positive proportional gain")
        target = goal + integral
        if feedback.gravity:
            target += self.planner.gravity_compensation(joints) / gains["kp"]
        if feedback.velocity_feedforward:
            target += gains["kd"] / gains["kp"] * velocity
        self.targets.update(command.targets)
        self.grippers.update(command.grippers)
        compensated = {**self.targets, **dict(zip(joints, map(float, target)))}
        return self.joint_targets_to_action(compensated, grippers=self.grippers)

    def control(self, obs: Mapping[str, Any]) -> dict[str, np.ndarray]:
        """Synchronize observations and execute exactly one interval of the program."""
        self.planner.sync(obs)
        if self.sequence is None:
            self.targets = self.planner.joint_positions()
            self.sequence = iter(self.program())
        while True:
            try:
                return self._action(next(self.active))
            except StopIteration:
                if self.finished:
                    return self._action(self.track(self.targets))
                try:
                    command = next(self.sequence)
                except StopIteration:
                    self.finished = True
                    return self._action(self.track(self.targets))
                self.active = self._expand(command)
