"""Observation-driven laboratory motion and independent IK planning."""

from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation

from byorobotsim.controller import Feedback
from byorobotsim.envs.task._reference import ReferenceGeometry


ARM_JOINTS = (
    "base_yaw_joint",
    "shoulder_pitch_joint",
    "shoulder_roll_joint",
    "elbow_pitch_joint",
    "forearm_roll_joint",
    "wrist_pitch_joint",
    "wrist_yaw_joint",
    "wrist_roll_joint",
)


class LaboratoryPlanning(ReferenceGeometry):
    """Calculate task contact constraints, IK branches, and collision-free routes."""

    FEEDBACK = Feedback(1.0, 0.1, gravity=True, velocity_feedforward=True)

    ARM_JOINTS = ARM_JOINTS

    TIP_LINK = "gripper__tool0"

    def initialize(self) -> None:
        """Initialize independent IK coordinates and feedback from the first observation."""
        self.initialize_arm(ARM_JOINTS)

        self.pitch_id = self.model.body("robot/wrist_pitch_joint__root").id
        for geom in range(self.model.ngeom):
            body = self.model.body(int(self.model.geom_bodyid[geom])).name or ""
            if body.startswith("robot/") and not body.startswith(
                ("robot/gripper", "robot/tool_neck", "robot/wrist_roll_joint", "robot/base_yaw_joint")
            ):
                self.model.geom_margin[geom] = 0.003

    def collision_depth(self, coordinates: np.ndarray, *, allow_door: bool = False) -> float:
        """Measure obstacle penetration in the separate planning state."""
        self.scratch.qpos[:] = self.measured.qpos
        self.scratch.qpos[self.addresses] = coordinates
        if self.grasp_transform is not None:
            self.planner.forward(self.scratch, mode="kinematics")
            rotation = Rotation.from_matrix(self.scratch.xmat[self.tip_id].reshape(3, 3))
            offset, relative_rotation = self.grasp_transform
            address = self.object_address
            self.scratch.qpos[address : address + 3] = self.scratch.xpos[self.tip_id] + rotation.apply(offset)
            self.scratch.qpos[address + 3 : address + 7] = (rotation * relative_rotation).as_quat(
                scalar_first=True
            )
        self.planner.forward(self.scratch, mode="position")
        maximum = 0.0
        for contact in self.scratch.contact:
            bodies = [int(self.model.geom_bodyid[geom]) for geom in (contact.geom1, contact.geom2)]
            if not any((body in self.robot_bodies for body in bodies)):
                continue
            names = [self.model.body(body).name or "" for body in bodies]
            finger_contact = any((name in {"robot/gripper__link7", "robot/gripper__link8"} for name in names))
            if (
                any((f"workspace/object/{self.task.get('OBJECT_ID', 'none')}" in name for name in names))
                and finger_contact
            ):
                continue
            if allow_door and any((name == "workspace/object/incubator/door" for name in names)):
                continue
            margin = max((float(self.model.geom_margin[geom]) for geom in (contact.geom1, contact.geom2)))
            maximum = max(maximum, margin - float(contact.dist))
        return maximum

    def inverse_kinematics(
        self, position: np.ndarray, orientation: Rotation, *, search: bool = False, allow_door: bool = False
    ) -> np.ndarray:
        """Solve the full fingertip pose using a scratch state and reject bad branches."""
        self.scratch.qpos[:] = self.measured.qpos
        beaker_placement = self.task.get("OBJECT_ID") == "beaker_glass" and (
            self.stage == "seat labware"
            or (self.stage == "withdraw fingers" and self.task["target_region_id"].startswith("incubator"))
        )
        tolerance = 0.002 if beaker_placement else 0.001

        def residual(coordinates: np.ndarray) -> np.ndarray:
            """Compare the candidate fingertip position and orientation to the goal."""
            self.scratch.qpos[self.addresses] = coordinates
            self.planner.forward(self.scratch, mode="kinematics")
            actual = Rotation.from_matrix(self.scratch.xmat[self.tip_id].reshape(3, 3))
            posture = (0.0001 if search else 0.003) * (coordinates - self.goal)
            return np.r_[
                self.scratch.xpos[self.tip_id] - position,
                0.3 * (orientation * actual.inv()).as_rotvec(),
                posture,
            ]

        seeds = [self.goal]
        if search:
            seeds += [self.rng.uniform(-2.8, 2.8, len(self.arm_joints)) for _ in range(180)]
        candidates = []
        for seed in seeds:
            fit = self.planner.solve_ik(
                residual,
                np.clip(seed, self.lower + 1e-05, self.upper - 1e-05),
                bounds=(self.lower, self.upper),
                max_nfev=90,
                ftol=1e-09,
                xtol=1e-09,
                gtol=1e-09,
            )
            coordinates = self.goal + (fit.x - self.goal + math.pi) % (2 * math.pi) - math.pi
            if (
                np.linalg.norm(fit.fun[:6]) < tolerance
                and self.collision_depth(coordinates, allow_door=allow_door) < 0.001
            ):
                candidates.append(coordinates)
                if not search:
                    return coordinates
        if not candidates and (not search):

            def constrained_residual(coordinates: np.ndarray) -> np.ndarray:
                """Use the redundant shoulder axis to move a blocked elbow or wrist."""
                error = residual(coordinates)
                return np.r_[
                    10.0 * error[:6],
                    0.01 * error[6:],
                    10.0 * max(0.0, self.collision_depth(coordinates, allow_door=allow_door) + 0.0005),
                ]

            fit = self.planner.solve_ik(
                constrained_residual,
                self.goal,
                bounds=(self.lower, self.upper),
                max_nfev=100,
                ftol=1e-09,
                xtol=1e-09,
                gtol=1e-09,
            )
            if (
                np.linalg.norm(residual(fit.x)[:6]) < tolerance
                and self.collision_depth(fit.x, allow_door=allow_door) < 0.001
            ):
                return fit.x
            for attempt in range(30):
                seed = np.clip(
                    self.goal + self.rng.normal(0.0, 0.18 if attempt < 10 else 0.4, len(self.arm_joints)),
                    self.lower + 1e-05,
                    self.upper - 1e-05,
                )
                fit = self.planner.solve_ik(
                    constrained_residual,
                    seed,
                    bounds=(self.lower, self.upper),
                    max_nfev=250,
                    ftol=1e-09,
                    xtol=1e-09,
                    gtol=1e-09,
                )
                if (
                    np.linalg.norm(residual(fit.x)[:6]) < tolerance
                    and self.collision_depth(fit.x, allow_door=allow_door) < 0.001
                ):
                    return fit.x
        if not candidates:
            depth = self.collision_depth(fit.x, allow_door=allow_door)
            blockers = [
                (
                    self.model.body(int(self.model.geom_bodyid[contact.geom1])).name,
                    self.model.body(int(self.model.geom_bodyid[contact.geom2])).name,
                    round(float(contact.dist), 4),
                )
                for contact in self.scratch.contact
                if contact.dist < -0.0005
            ]
            raise RuntimeError(
                f"No collision-free IK during {self.stage}: {position.tolist()}, error={np.linalg.norm(fit.fun):.5g}, depth={depth:.5g}, contacts={blockers[:5]}"
            )
        self.solutions = candidates

        def preference(coordinates: np.ndarray) -> float:
            """Keep the wrist above and to the right of an incubator approach."""
            self.scratch.qpos[self.addresses] = coordinates
            self.planner.forward(self.scratch, mode="kinematics")
            rightward = (
                max(0.0, position[0] + 0.08 - self.scratch.xpos[self.pitch_id, 0])
                if orientation.as_matrix()[1, 2] > 0.8
                else 0.0
            )
            return float(np.linalg.norm(coordinates - self.goal)) + 30.0 * rightward

        candidates.sort(key=preference)
        for coordinates in candidates[:30]:
            if all(
                (
                    self.collision_depth(
                        self.goal + fraction * (coordinates - self.goal), allow_door=allow_door
                    )
                    < 0.0001
                    for fraction in np.linspace(0.0, 1.0, 60)
                )
            ):
                return coordinates
        return candidates[0]

    def plan_joint_path(self, target: np.ndarray) -> list[np.ndarray]:
        """Calculate and smooth a collision-free joint path without executing it."""
        start = self.goal.copy()
        allow_door = not "OBJECT_ID" in self.task

        def clear(first: np.ndarray, second: np.ndarray) -> bool:
            """Check a joint-space edge at a conservative angular resolution."""
            count = max(2, math.ceil(float(np.max(np.abs(second - first))) / 0.015))
            return all(
                (
                    self.collision_depth(first + fraction * (second - first), allow_door=allow_door) < 0.001
                    for fraction in np.linspace(0.0, 1.0, count)
                )
            )

        path = [start, target]
        if not clear(start, target):
            trees = [[start], [target]]
            parents = [[-1], [-1]]
            path = []
            for iteration in range(24000):
                side = iteration % 2
                other = 1 - side
                draw = self.rng.random()
                sample = (
                    trees[other][0]
                    if draw < 0.15
                    else self.rng.uniform(np.minimum(start, target) - 0.8, np.maximum(start, target) + 0.8)
                    if draw < 0.8
                    else self.rng.uniform(-math.pi, math.pi, len(self.arm_joints))
                )
                nearest = int(np.argmin(np.linalg.norm(np.asarray(trees[side]) - sample, axis=1)))
                delta = sample - trees[side][nearest]
                candidate = trees[side][nearest] + delta * min(
                    1.0, 0.3 / max(float(np.linalg.norm(delta)), 1e-09)
                )
                if not clear(trees[side][nearest], candidate):
                    continue
                trees[side].append(candidate)
                parents[side].append(nearest)
                connection = int(np.argmin(np.linalg.norm(np.asarray(trees[other]) - candidate, axis=1)))
                if not clear(candidate, trees[other][connection]):
                    continue
                halves = []
                for tree_side, index in ((side, len(trees[side]) - 1), (other, connection)):
                    branch = []
                    while index >= 0:
                        branch.append(trees[tree_side][index])
                        index = parents[tree_side][index]
                    halves.append(branch)
                path = (
                    list(reversed(halves[0])) + halves[1]
                    if side == 0
                    else list(reversed(halves[1])) + halves[0]
                )
                break
            if not path:
                raise RuntimeError(f"No collision-free arm path during {self.stage}")
            for _ in range(120):
                if len(path) <= 2:
                    break
                first, last = sorted(self.rng.choice(len(path), 2, replace=False))
                if last > first + 1 and clear(path[first], path[last]):
                    path[first + 1 : last] = []
        return path

    def plan_cartesian_route(
        self, positions: list[np.ndarray], orientation: Rotation, *, anchor: int
    ) -> list[list[np.ndarray]]:
        """Select a continuous collision-free IK branch before grasping the object."""
        physical_goal = self.goal.copy()
        self.inverse_kinematics(positions[anchor], orientation, search=True)
        candidates = self.solutions.copy()
        saved_grasp = self.grasp_transform
        self.grasp_transform = None
        failures = []
        options = []

        def solve(position: np.ndarray) -> np.ndarray | None:
            """Continue the current IK branch without a joint-space detour."""
            previous = self.goal.copy()

            def residual(q: np.ndarray) -> np.ndarray:
                """Prioritize the exact tool pose while damping changes of posture."""
                self.scratch.qpos[self.addresses] = q
                self.planner.forward(self.scratch, mode="kinematics")
                rotation = Rotation.from_matrix(self.scratch.xmat[self.tip_id].reshape(3, 3))
                return np.r_[
                    self.scratch.xpos[self.tip_id] - position,
                    0.3 * (orientation * rotation.inv()).as_rotvec(),
                    0.001 * (q - previous),
                ]

            previous_position = residual(previous)[:3] + position

            def acceptable(q: np.ndarray) -> bool:
                """Check larger null-space moves at intermediate tool poses as well."""
                if np.linalg.norm(residual(q)[:6]) > 0.002 or self.collision_depth(q) > 0.0015:
                    return False
                change = float(np.max(np.abs(q - previous)))
                if change < 0.15:
                    return True
                for fraction in np.linspace(0.0, 1.0, max(10, math.ceil(change / 0.015))):
                    intermediate = previous + fraction * (q - previous)
                    error = residual(intermediate)[:6]
                    error[:3] += position - (previous_position + fraction * (position - previous_position))
                    if (
                        np.linalg.norm(error[:3]) > 0.0025
                        or np.linalg.norm(error[3:]) > 0.003
                        or self.collision_depth(intermediate) > 0.0015
                    ):
                        return False
                return True

            fit = self.planner.solve_ik(residual, previous, max_nfev=60, ftol=1e-09, xtol=1e-09, gtol=1e-09)
            if acceptable(fit.x):
                return fit.x

            def constrained(q: np.ndarray) -> np.ndarray:
                """Move the redundant axis away from an obstacle while preserving pose."""
                error = residual(q)
                return np.r_[
                    10.0 * error[:6], 0.1 * error[6:], 10.0 * max(0.0, self.collision_depth(q) + 0.0001)
                ]

            for seed in (previous, previous + self.rng.normal(0.0, 0.06, len(previous))):
                fit = self.planner.solve_ik(
                    constrained, seed, max_nfev=100, ftol=1e-08, xtol=1e-08, gtol=1e-08
                )
                if acceptable(fit.x):
                    return fit.x
            self.last_plan_failure = (
                position.tolist(),
                float(np.linalg.norm(residual(fit.x)[:6])),
                self.collision_depth(fit.x),
                float(np.max(np.abs(fit.x - previous))),
            )
            return None

        for candidate in candidates:
            plans = [None] * (len(positions) - 1)
            failed = False
            for direction, indices in ((1, range(anchor, len(positions) - 1)), (-1, range(anchor, 0, -1))):
                self.goal = candidate.copy()
                for index in indices:
                    first, last = (positions[index], positions[index + direction])
                    path = [self.goal.copy()]
                    count = max(2, math.ceil(float(np.linalg.norm(last - first)) / 0.004))
                    for fraction in np.linspace(0.0, 1.0, count)[1:]:
                        position = first + fraction * (last - first)
                        q = solve(position)
                        if q is None:
                            previous = self.goal.copy()
                            self.scratch.qpos[self.addresses] = previous
                            self.planner.forward(self.scratch, mode="kinematics")
                            start_position = self.scratch.xpos[self.tip_id].copy()
                            inserted = []
                            for subdivisions in (2, 4, 8):
                                self.goal = previous.copy()
                                inserted = []
                                for blend in np.linspace(0.0, 1.0, subdivisions + 1)[1:]:
                                    q = solve(start_position + blend * (position - start_position))
                                    if q is None:
                                        break
                                    self.goal = q
                                    inserted.append(q.copy())
                                if q is not None:
                                    break
                            if q is None:
                                failed = True
                                break
                            path.extend(inserted[:-1])
                        self.goal = q
                        path.append(q.copy())
                    if failed:
                        failures.append((index, self.last_plan_failure))
                        break
                    plans[index if direction == 1 else index - 1] = (
                        path if direction == 1 else list(reversed(path))
                    )
                if failed:
                    break
            if not failed:
                start = plans[0][0]
                depths = [
                    self.collision_depth(physical_goal + fraction * (start - physical_goal))
                    for fraction in np.linspace(0.0, 1.0, 60)
                ]
                score = sum((depth > 0.001 for depth in depths))
                options.append((score, float(np.linalg.norm(start - physical_goal)), plans))
                if score == 0:
                    break
        self.goal = physical_goal
        self.grasp_transform = saved_grasp
        if options:
            options.sort(key=lambda option: option[:2])
            return options[0][2]
        raise RuntimeError(f"No continuous collision-free grasp-to-placement route: {failures[-5:]}")
