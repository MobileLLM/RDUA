"""Observation-driven server_rack motion and independent IK planning."""

from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation

from byorobotsim.controller import Feedback
from byorobotsim.envs.task._reference import ReferenceGeometry


ARM_JOINTS = ("yaw", "shoulder", "elbow", "forearm_roll", "wrist_pitch", "tool_roll")
FRONT_ROTATION = np.column_stack(([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]))


class RackPlanning(ReferenceGeometry):
    """Calculate rack access poses, collision constraints, and approach paths."""

    FEEDBACK = Feedback(3.0, 0.22, gravity=False, velocity_feedforward=False)

    ARM_JOINTS = ARM_JOINTS

    FRONT_ROTATION = FRONT_ROTATION

    TIP_LINK = "gripper__tool0"

    def initialize(self) -> None:
        """Initialize independent IK coordinates and feedback from the first observation."""
        self.initialize_arm(ARM_JOINTS)

        self.kinematics = self.scratch
        self.side = -1.0 if self.task["ENTITY_ID"] == "left_rack" else 1.0

    def inverse_kinematics(
        self, position: np.ndarray, rotation: np.ndarray, seed: np.ndarray | None = None
    ) -> np.ndarray:
        """Solve tool pose on an independent kinematic state, rejecting unreachable goals."""

        def residual(joints: np.ndarray) -> np.ndarray:
            """Measure translation and orientation error for the six physical joints."""
            self.kinematics.qpos[self.addresses] = joints
            self.planner.forward(self.kinematics, mode="kinematics")
            current = self.kinematics.xmat[self.tip_id].reshape(3, 3)
            angular = Rotation.from_matrix(rotation @ current.T).as_rotvec()
            return np.r_[self.kinematics.xpos[self.tip_id] - position, 0.3 * angular]

        solution = self.planner.solve_ik(
            residual,
            self.goal if seed is None else seed,
            bounds=(-4.0 * math.pi + 0.001, 4.0 * math.pi - 0.001),
            max_nfev=100,
            ftol=1e-09,
            xtol=1e-09,
            gtol=1e-09,
        )
        if np.linalg.norm(solution.fun) > 0.0002:
            raise RuntimeError(f"Unreachable waypoint during {self.stage}: {position}, error={solution.fun}")
        return solution.x

    def collision_free(self, joints: np.ndarray) -> bool:
        """Check arm and scene contacts without changing the live physics state."""
        self.kinematics.qpos[self.addresses] = joints
        self.planner.forward(self.kinematics, mode="full")
        for contact in self.kinematics.contact:
            first = self.model.body(int(self.model.geom_bodyid[contact.geom1])).name
            second = self.model.body(int(self.model.geom_bodyid[contact.geom2])).name
            if "robot/" in first + second and contact.dist < -2e-05:
                return False
        return True

    def collision_free_segment(self, start: np.ndarray, end: np.ndarray) -> bool:
        """Sample a joint-space edge finely enough to reject intervening obstacles."""
        count = max(2, math.ceil(float(np.max(np.abs(end - start))) / 0.035) + 1)
        return all(
            (
                self.collision_free(start + fraction * (end - start))
                for fraction in np.linspace(0.0, 1.0, count)
            )
        )

    def plan_approach(self, target: np.ndarray, grip: float) -> list[np.ndarray]:
        """Find and smooth a deterministic bidirectional RRT path to a clear pregrasp."""
        for joint, value in self.gripper_targets(grip).items():
            self.kinematics.qpos[self.model.joint(f"robot/{joint}").qposadr[0]] = value
        start = self.goal.copy()
        if not self.collision_free(start) or not self.collision_free(target):
            raise RuntimeError("Approach planning requires collision-free endpoints")
        if self.collision_free_segment(start, target):
            return [target]
        rng = np.random.default_rng(17)
        trees = [([start], [-1]), ([target], [-1])]
        lower = np.minimum(start, target) - 1.8
        upper = np.maximum(start, target) + 1.8

        def extend(tree: tuple[list[np.ndarray], list[int]], sample: np.ndarray) -> tuple[int, bool]:
            """Extend one tree toward a sample while keeping every new edge collision-free."""
            nodes, parents = tree
            nearest = int(np.argmin(np.linalg.norm(np.asarray(nodes) - sample, axis=1)))
            delta = sample - nodes[nearest]
            distance = float(np.linalg.norm(delta))
            candidate = sample if distance <= 0.3 else nodes[nearest] + delta * (0.3 / distance)
            if not self.collision_free_segment(nodes[nearest], candidate):
                return (nearest, False)
            nodes.append(candidate.copy())
            parents.append(nearest)
            return (len(nodes) - 1, True)

        for iteration in range(5000):
            first = iteration % 2
            second = 1 - first
            sample = trees[second][0][0] if iteration % 5 == 0 else rng.uniform(lower, upper)
            index, moved = extend(trees[first], sample)
            if not moved:
                continue
            destination = trees[first][0][index]
            for _ in range(100):
                opposite, moved = extend(trees[second], destination)
                if not moved:
                    break
                if np.linalg.norm(trees[second][0][opposite] - destination) > 1e-07:
                    continue
                indices = [0, 0]
                indices[first], indices[second] = (index, opposite)
                halves: list[list[np.ndarray]] = []
                for tree, last in zip(trees, indices):
                    branch = []
                    while last >= 0:
                        branch.append(tree[0][last])
                        last = tree[1][last]
                    halves.append(branch)
                path = list(reversed(halves[0])) + halves[1][1:]
                smoothed = [path[0]]
                cursor = 0
                while cursor < len(path) - 1:
                    following = len(path) - 1
                    while not self.collision_free_segment(path[cursor], path[following]):
                        following -= 1
                    smoothed.append(path[following])
                    cursor = following
                return smoothed[1:]
        raise RuntimeError("No collision-free approach was found within the planning budget")

    def plan_panel_approach(
        self, center: np.ndarray, switching: bool, grip: float
    ) -> tuple[list[np.ndarray], np.ndarray, np.ndarray]:
        """Find a clear arm branch that can reach and actuate the requested panel control."""
        for joint, value in self.gripper_targets(grip).items():
            self.kinematics.qpos[self.model.joint(f"robot/{joint}").qposadr[0]] = value
        rng = np.random.default_rng(6)
        chosen = None
        planned_path = None
        seen: list[np.ndarray] = []
        for degrees in (25.0, 45.0, 0.0):
            rotation = (
                Rotation.from_rotvec([0.0, 0.0, -self.side * math.radians(degrees)]).as_matrix()
                @ FRONT_ROTATION
            )
            if switching:
                rotation = rotation @ Rotation.from_rotvec([0.0, 0.0, math.pi / 2.0]).as_matrix()
            approach = rotation[:, 2]
            for _ in range(70):
                try:
                    candidate = self.inverse_kinematics(
                        center - 0.14 * approach, rotation, seed=rng.uniform(-math.pi, math.pi, 6)
                    )
                    candidate = self.goal + (candidate - self.goal + math.pi) % (2.0 * math.pi) - math.pi
                    if any((np.linalg.norm(candidate - previous) < 0.01 for previous in seen)):
                        continue
                    seen.append(candidate)
                    if not self.collision_free(candidate):
                        continue
                    probe = candidate.copy()
                    for setback in np.linspace(0.14, 0.04 if switching else 0.008, 18):
                        probe = self.inverse_kinematics(center - setback * approach, rotation, seed=probe)
                        if not self.collision_free(probe):
                            break
                    else:
                        planned_path = self.plan_approach(candidate, grip)
                        chosen = candidate
                        break
                except RuntimeError:
                    continue
            if chosen is not None:
                break
        if chosen is None:
            raise RuntimeError("No reachable, unobstructed fingertip approach exists for this control")
        return planned_path, approach, rotation
