"""Generic MuJoCo planning tools operating exclusively on private model state."""

from __future__ import annotations

from collections.abc import Callable, Mapping
import math
from typing import Any

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ....mujoco_assets import load_model


class MujocoPlanner:
    """Provide observation synchronization, FK, IK, collision checks, and paths."""

    def __init__(self, context: Mapping[str, Any]) -> None:
        """Compile copied scene geometry without retaining a simulation handle."""
        self.context = context
        metadata = context["planning"]
        self.model = load_model(metadata["scene_xml"])
        self.model.opt.gravity[:] = metadata["gravity"]
        self.measured = mujoco.MjData(self.model)
        self.scratch = mujoco.MjData(self.model)
        for name, value in metadata["initial_joints"].items():
            self.measured.qpos[self.model.joint(name).qposadr[0]] = value
        self.joint_ids = tuple(context["joint_ids"])
        self.joint_addresses = np.asarray(
            [self.model.joint(f"robot/{name}").qposadr[0] for name in self.joint_ids]
        )
        self.joint_dofs = np.asarray([self.model.joint(f"robot/{name}").dofadr[0] for name in self.joint_ids])
        self.bindings: list[tuple[str, str, bool]] = []
        self.joint_names: tuple[str, ...] = ()
        self.allowed_contacts: set[frozenset[str]] = set()
        self.collision_check: Callable[[np.ndarray], bool] | None = None
        self.robot_bodies = {
            body
            for body in range(self.model.nbody)
            if (self.model.body(body).name or "").startswith("robot/")
        }

    def bind_state(self, joint: str, observation: str, *, free_body: bool = False) -> None:
        """Bind an explicitly named scene joint to a privileged observation field."""
        self.model.joint(joint)
        self.bindings.append((joint, observation, free_body))

    def sync(self, obs: Mapping[str, Any]) -> None:
        """Copy robot and explicitly bound scene coordinates into private state."""
        positions = np.asarray(obs["joint_position"], dtype=float)
        velocities = np.asarray(obs["joint_velocity"], dtype=float)
        if positions.shape != self.joint_addresses.shape or velocities.shape != self.joint_dofs.shape:
            raise ValueError("Observed robot coordinates do not match the planning model")
        if not np.isfinite(positions).all() or not np.isfinite(velocities).all():
            raise ValueError("Observed robot state must be finite")
        self.measured.qpos[self.joint_addresses] = positions
        self.measured.qvel[self.joint_dofs] = velocities
        privileged = obs.get("privileged_obs", {})
        for joint, key, free_body in self.bindings:
            frame = np.asarray(privileged[key], dtype=float)
            if not np.isfinite(frame).all():
                raise ValueError(f"Observed {key} must be finite")
            address = int(self.model.joint(joint).qposadr[0])
            if free_body:
                if frame.shape != (7,):
                    raise ValueError(f"Observed {key} must contain XYZ and WXYZ")
                self.measured.qpos[address : address + 7] = frame
            else:
                self.measured.qpos[address] = frame[0]
        mujoco.mj_forward(self.model, self.measured)

    def configure(self, joints: tuple[str, ...], tip_link: str) -> None:
        """Select the arm coordinates and tool frame used by standard planning calls."""
        ranges = {
            joint: limits
            for spec in self.context["actions"].values()
            for joint, limits in spec["joint_target_ranges"].items()
        }
        self.joint_names = tuple(joints)
        ids = [self.model.joint(f"robot/{name}").id for name in joints]
        self.addresses = self.model.jnt_qposadr[ids]
        self.dofs = self.model.jnt_dofadr[ids]
        self.lower = np.asarray([ranges[joint][0] for joint in joints])
        self.upper = np.asarray([ranges[joint][1] for joint in joints])
        self.tip_id = self.model.body(f"robot/{tip_link}").id
        self.scratch.qpos[:] = self.measured.qpos

    def joint_positions(self) -> dict[str, float]:
        """Return observed positions for the configured arm in physical units."""
        return dict(zip(self.joint_names, map(float, self.measured.qpos[self.addresses])))

    def joint_velocities(self) -> dict[str, float]:
        """Return observed velocities for the configured arm in physical units."""
        return dict(zip(self.joint_names, map(float, self.measured.qvel[self.dofs])))

    def gravity_compensation(self, joints: tuple[str, ...]) -> np.ndarray:
        """Return observed bias forces, including gravity, without changing state."""
        dofs = [self.model.joint(f"robot/{name}").dofadr[0] for name in joints]
        return self.measured.qfrc_bias[dofs].copy()

    def forward(self, state: Any, *, mode: str = "full") -> None:
        """Refresh derived scratch quantities without integrating simulation time."""
        operations = {
            "full": mujoco.mj_forward,
            "kinematics": mujoco.mj_kinematics,
            "position": mujoco.mj_fwdPosition,
            "velocity": mujoco.mj_fwdVelocity,
        }
        if mode not in operations:
            raise ValueError(f"Unknown forward calculation: {mode}")
        operations[mode](self.model, state)

    def inverse_dynamics(self, state: Any) -> np.ndarray:
        """Calculate candidate bias forces for load and joint-effort constraints."""
        forces = np.zeros(self.model.nv)
        mujoco.mj_rne(self.model, state, 0, forces)
        return forces

    def forward_kinematics(self, targets: Mapping[str, float]) -> tuple[np.ndarray, np.ndarray]:
        """Calculate a tool frame in scratch state while preserving measured state."""
        self.scratch.qpos[:] = self.measured.qpos
        self.scratch.qpos[self.addresses] = [targets[joint] for joint in self.joint_names]
        mujoco.mj_kinematics(self.model, self.scratch)
        return self.scratch.xpos[self.tip_id].copy(), self.scratch.xquat[self.tip_id].copy()

    def solve_ik(self, residual: Callable[[np.ndarray], np.ndarray], seed: np.ndarray, **options: Any) -> Any:
        """Fit custom tool constraints using the same bounded numerical solver."""
        return least_squares(residual, seed, **options)

    def inverse_kinematics(
        self, position: np.ndarray, quaternion: np.ndarray | None = None
    ) -> dict[str, float]:
        """Solve a position or full tool pose within physical joint limits."""
        target = np.asarray(position, dtype=float)
        orientation = None if quaternion is None else Rotation.from_quat(quaternion, scalar_first=True)
        reference = self.measured.qpos[self.addresses].copy()
        self.scratch.qpos[:] = self.measured.qpos

        def residual(coordinates: np.ndarray) -> np.ndarray:
            """Evaluate tool translation, optional rotation, and weak posture cost."""
            self.scratch.qpos[self.addresses] = coordinates
            mujoco.mj_kinematics(self.model, self.scratch)
            error = self.scratch.xpos[self.tip_id] - target
            if orientation is not None:
                actual = Rotation.from_matrix(self.scratch.xmat[self.tip_id].reshape(3, 3))
                error = np.r_[error, 0.3 * (orientation * actual.inv()).as_rotvec()]
            return np.r_[error, 0.0001 * (coordinates - reference)]

        fit = self.solve_ik(
            residual,
            np.clip(reference, self.lower, self.upper),
            bounds=(self.lower, self.upper),
            max_nfev=150,
        )
        width = 3 if orientation is None else 6
        if np.linalg.norm(fit.fun[:width]) > 0.001:
            raise RuntimeError("Tool goal is unreachable within the configured joint limits")
        return dict(zip(self.joint_names, map(float, fit.x)))

    def collision_free(self, coordinates: np.ndarray) -> bool:
        """Check scene and self collisions with explicit permitted body pairs."""
        if self.collision_check is not None:
            return self.collision_check(coordinates)
        self.scratch.qpos[:] = self.measured.qpos
        self.scratch.qpos[self.addresses] = coordinates
        mujoco.mj_fwdPosition(self.model, self.scratch)
        for contact in self.scratch.contact:
            bodies = [int(self.model.geom_bodyid[geom]) for geom in contact.geom]
            if not self.robot_bodies.intersection(bodies):
                continue
            names = frozenset(self.model.body(body).name or "" for body in bodies)
            if names not in self.allowed_contacts and contact.dist < -0.00002:
                return False
        return True

    def is_collision_free(self, targets: Mapping[str, float]) -> bool:
        """Check a physical joint mapping using the configured contact constraints."""
        coordinates = np.asarray([targets[joint] for joint in self.joint_names], dtype=float)
        return self.collision_free(coordinates)

    def plan_joints(self, targets: Mapping[str, float]) -> list[dict[str, float]]:
        """Find a deterministic collision-free joint path using bidirectional RRT."""
        start = self.measured.qpos[self.addresses].copy()
        target = np.asarray([targets[joint] for joint in self.joint_names], dtype=float)
        if not np.isfinite(target).all():
            raise ValueError("Joint goal must be finite")
        if np.any(target < self.lower) or np.any(target > self.upper):
            raise ValueError("Joint goal exceeds physical limits")

        def clear(first: np.ndarray, second: np.ndarray) -> bool:
            """Reject edges with intervening contacts at 0.025-radian resolution."""
            count = max(2, math.ceil(float(np.max(np.abs(second - first))) / 0.025) + 1)
            return all(
                self.collision_free(first + fraction * (second - first))
                for fraction in np.linspace(0.0, 1.0, count)
            )

        if not self.collision_free(start) or not self.collision_free(target):
            raise RuntimeError("Planning requires collision-free start and goal configurations")
        if clear(start, target):
            return [dict(targets)]
        rng = np.random.default_rng(0)
        trees = [([start], [-1]), ([target], [-1])]

        def extend(index: int, sample: np.ndarray) -> tuple[int, bool]:
            """Extend one search tree toward a sample through a checked edge."""
            nodes, parents = trees[index]
            nearest = int(np.argmin(np.linalg.norm(np.asarray(nodes) - sample, axis=1)))
            delta = sample - nodes[nearest]
            distance = float(np.linalg.norm(delta))
            candidate = sample if distance <= 0.25 else nodes[nearest] + delta * (0.25 / distance)
            if not clear(nodes[nearest], candidate):
                return nearest, False
            nodes.append(candidate.copy())
            parents.append(nearest)
            return len(nodes) - 1, True

        for iteration in range(10000):
            first, second = iteration % 2, 1 - iteration % 2
            sample = trees[second][0][0] if iteration % 5 == 0 else rng.uniform(self.lower, self.upper)
            index, moved = extend(first, sample)
            if not moved:
                continue
            destination = trees[first][0][index]
            for _ in range(100):
                opposite, moved = extend(second, destination)
                if not moved:
                    break
                if np.linalg.norm(trees[second][0][opposite] - destination) < 1e-8:
                    branches = []
                    for tree, node in ((first, index), (second, opposite)):
                        branch = []
                        while node >= 0:
                            branch.append(trees[tree][0][node])
                            node = trees[tree][1][node]
                        branches.append(branch)
                    if first == 1:
                        branches.reverse()
                    path = list(reversed(branches[0])) + branches[1][1:]
                    return [dict(zip(self.joint_names, map(float, point))) for point in path[1:]]
        raise RuntimeError("No collision-free joint path found within the planning budget")
