"""Local or scene-aware cuRobo IK with endpoint checks and visual witnesses."""

import mujoco
import numpy as np

from codesign.targets import target_tolerances, candidate_poses

from byorobotsim.sim.engines.base.naming import robot_joint, robot_link, scene_camera
from .scene import matrix, pose_dict, scoped_id
from .target_resolution import copy_data, resolve_target
from .kinematics import solve_ik
from .local_collision import CollisionAvoidance


class ReachabilityTools:
    def __init__(self, owner):
        self.owner = owner
        self.results = []

    def _chain(self, robot_id, end_effector_id):
        o = self.owner
        if o.env is None:
            raise ValueError('Submit a successfully compiled current design before validating reachability')
        if robot_id not in o.env.robots:
            raise ValueError(f'Unknown robot: {robot_id}')
        robot = o.env.robots[robot_id]
        if end_effector_id is None:
            if len(robot.gripper_controls) != 1:
                raise ValueError(f'Select end_effector_id from {list(robot.gripper_controls)}')
            end_effector_id = next(iter(robot.gripper_controls))
        if end_effector_id not in robot.gripper_controls:
            raise ValueError(f'Unknown end effector: {end_effector_id}')
        module = None if robot.voxel is None else robot.voxel.modules.get(end_effector_id)
        if getattr(module, 'profile', None) != 'piper_hand':
            raise ValueError('Reachability currently supports modular piper_hand end effectors only')
        local_root = robot.module_links.get((end_effector_id, 'world'))
        if local_root is None:
            raise ValueError('Piper asset root world link is unavailable')
        body = o.model.body(robot_link(scoped_id(o.env, robot_id, local_root))).id
        ancestors, node = set(), body
        while node:
            ancestors.add(node)
            node = int(o.model.body_parentid[node])
        # Restrict to this instance and this end effector's chain; never move other arms.
        controlled = {key for control in robot.gripper_controls.values() for key in control.open_targets}
        joints = []
        for joint in robot.joints:
            if joint.type not in ('revolute', 'prismatic') or joint.id in controlled or not joint.control.motorized:
                continue
            index = o.model.joint(robot_joint(scoped_id(o.env, robot_id, joint.id))).id
            if int(o.model.jnt_bodyid[index]) in ancestors:
                joints.append(index)
        fingers = {o.model.body(robot_link(scoped_id(o.env, robot_id, joint.child_link))).id
                   for joint in robot.joints if joint.id in robot.gripper_controls[end_effector_id].open_targets}
        return robot, end_effector_id, body, joints, fingers

    @staticmethod
    def _pose(model, data, body):
        return data.xpos[body] + matrix(data.xquat[body]) @ np.array([0., 0., .13]), data.xquat[body].copy()

    @staticmethod
    def _error(position, quaternion, target_p, target_q):
        # Measure the shortest world-frame orientation error.
        inverse = quaternion * [1, -1, -1, -1]
        delta = np.empty(4)
        mujoco.mju_mulQuat(delta, target_q, inverse)
        if delta[0] < 0:
            delta *= -1
        angular = np.empty(3)
        mujoco.mju_quat2Vel(angular, delta, 1.)
        return target_p - position, angular

    def _contacts(self, data, fingers, contact_body):
        o = self.owner
        blocked, allowed = [], []
        for contact in data.contact:
            a, b = map(int, contact.geom)
            bodies = [int(o.model.geom_bodyid[g]) for g in (a, b)]
            names = [o.model.body(body).name or '' for body in bodies]
            if not any(name.startswith('robot/') for name in names):
                continue
            is_allowed = contact_body is not None and (
                bodies[0] in fingers and bodies[1] == contact_body or
                bodies[1] in fingers and bodies[0] == contact_body)
            item = dict(bodies=names, geom_ids=[a, b], penetration_m=max(0., float(-contact.dist)))
            # Intended contact permits surface contact, never deep interpenetration.
            if is_allowed and contact.dist >= -.001:
                allowed.append(item)
            elif contact.dist < -.001:
                blocked.append(item)
        return blocked, allowed

    def _local_ik(self, baseline, body, joints, fingers, target, attempts, max_iterations):
        """Joint-limited pose and collision optimization with backtracking."""
        o = self.owner
        addresses, dofs = o.model.jnt_qposadr[joints], o.model.jnt_dofadr[joints]
        limits = np.array([o.model.jnt_range[j] if o.model.jnt_limited[j] else [-np.pi, np.pi]
                           for j in joints]).reshape(-1, 2)
        target_p = np.asarray(target['pose_world']['position_m'])
        target_q = np.asarray(target['pose_world']['quaternion_wxyz'])
        position_tol, orientation_tol = target_tolerances(target)
        rng = np.random.default_rng(o.args.seed)
        jp, jr = np.zeros((3, o.model.nv)), np.zeros((3, o.model.nv))
        avoidance = CollisionAvoidance(o.model, baseline, dofs, fingers, target.get('contact_body_id'))
        model, data = avoidance.model, avoidance.data
        best, best_score = None, (float('inf'), float('inf'))

        def evaluate():
            mujoco.mj_forward(model, data)
            position, quaternion = self._pose(model, data, body)
            pe, re = self._error(position, quaternion, target_p, target_q)
            collision_error, collision_jac = avoidance.terms()
            error = np.r_[pe, .2 * re, avoidance.weight * collision_error]
            return position, pe, re, collision_error, collision_jac, error

        for attempt in range(attempts):
            mujoco.mj_copyData(data, model, baseline)
            if joints:
                data.qpos[addresses] = (np.clip(data.qpos[addresses], limits[:, 0], limits[:, 1])
                                        if attempt == 0 else rng.uniform(limits[:, 0], limits[:, 1]))
            for iteration in range(max_iterations + 1):
                position, pe, re, collision_error, collision_jac, error = evaluate()
                position_error, orientation_error = np.linalg.norm(pe), np.linalg.norm(re)
                reached = position_error <= position_tol and orientation_error <= orientation_tol
                contacts = self._contacts(data, fingers, target.get('contact_body_id'))[0]
                clear = not contacts and np.max(collision_error, initial=0.) <= 1e-5
                merit = float(error @ error)
                score = (0 if reached and clear else 1 if not contacts else 2, merit)
                if score < best_score:
                    best, best_score = data.qpos.copy(), score
                if (reached and clear) or not joints or iteration == max_iterations:
                    break
                mujoco.mj_jac(model, data, jp, jr, position, body)
                jac = np.vstack((jp[:, dofs], .2 * jr[:, dofs], avoidance.weight * collision_jac))
                delta = np.linalg.solve(jac.T @ jac + .001 * np.eye(len(joints)), jac.T @ error)
                delta *= min(1., .2 / max(np.max(np.abs(delta)), 1e-12))
                current = data.qpos[addresses].copy()
                for scale in (1., .5, .25, .125, .0625, .03125):
                    data.qpos[addresses] = np.clip(current + scale * delta, limits[:, 0], limits[:, 1])
                    trial_error = evaluate()[-1]
                    if float(trial_error @ trial_error) < merit - 1e-12:
                        break
                else:
                    break
            if best_score[0] == 0 or not joints:
                break
        baseline.qpos[:] = best
        return attempt + 1

    def validate_reachability(self, robot_id, end_effector_id=None, target_id=None, pose=None,
                              attempts=8, max_iterations=150):
        if target_id is None or pose is not None:
            return self._validate_candidate(robot_id, end_effector_id, target_id, pose,
                                            attempts, max_iterations)
        target = next((t for t in self.owner.targets['targets'] if t['id'] == target_id), None)
        if target is None:
            raise ValueError(f'Unknown target: {target_id}')
        results = []
        for index in range(len(candidate_poses(target))):
            result = self._validate_candidate(robot_id, end_effector_id, target_id, None,
                                              attempts, max_iterations, index)
            results.append(result)
            if result['status'] == 'reachable':
                break
        selected = next((r for r in results if r['status'] == 'reachable'), results[0])
        result = dict(selected, candidate_results=results,
                      candidate_count=len(candidate_poses(target)),
                      selected_candidate_index=(selected['target']['candidate_index']
                                                if selected['status'] == 'reachable' else None))
        self.results.append(result)
        return result

    def _validate_candidate(self, robot_id, end_effector_id=None, target_id=None, pose=None,
                              attempts=8, max_iterations=150, candidate_index=0):
        o = self.owner
        robot, ee, body, joints, fingers = self._chain(robot_id, end_effector_id)
        if (target_id is None) == (pose is None):
            raise ValueError('Provide exactly one of target_id or world-frame pose')
        if type(attempts) is not int or not 1 <= attempts <= 32 or type(max_iterations) is not int or not 1 <= max_iterations <= 500:
            raise ValueError('attempts must be 1..32 and max_iterations 1..500')
        if target_id is not None:
            baseline, target = resolve_target(o, target_id, candidate_index)
        else:
            baseline, target = copy_data(o), dict(pose_world=pose, contact_body_id=None,
                requested_opening_m=.07, compatibility='within_nominal_opening')
        try:
            target_p = np.asarray(target['pose_world']['position_m'], dtype=float)
            target_q = np.asarray(target['pose_world']['quaternion_wxyz'], dtype=float)
        except (KeyError, TypeError) as exc:
            raise ValueError('pose requires position_m and quaternion_wxyz') from exc
        if target_p.shape != (3,) or target_q.shape != (4,) or not np.isfinite(np.r_[target_p, target_q]).all() or not np.isclose(np.linalg.norm(target_q), 1., atol=1e-5):
            raise ValueError('Target must have a finite position and unit wxyz quaternion')
        position_tol, orientation_tol = target_tolerances(target)
        public_target = {k: v for k, v in target.items() if k != 'contact_body_id'}
        result = dict(revision=o.loaded_revision, robot_id=robot_id, end_effector_id=ee, target=public_target,
            scope='Static TCP pose and active endpoint contacts; no motion planning or grasp certification',
            untested=['motion planning', 'grasp stability', 'task success', 'collision-filtered pairs'],
            position_tolerance_m=position_tol, orientation_tolerance_rad=orientation_tol)
        if target['compatibility'] != 'within_nominal_opening':
            result.update(status='gripper_incompatible', attempts=0, joint_positions={}, images=[])
            if target_id is None:
                self.results.append(result)
            return result
        opening = target['requested_opening_m']
        for local, value in robot.gripper_controls[ee].open_targets.items():
            joint = o.model.joint(robot_joint(scoped_id(o.env, robot_id, local))).id
            baseline.qpos[o.model.jnt_qposadr[joint]] = value * opening / .07
        mujoco.mj_forward(o.model, baseline)
        backend = 'curobo' if getattr(o.args, 'manipulation_url', None) else 'local'
        solution = None
        used_attempts = 1
        if backend == 'local':
            used_attempts = self._local_ik(baseline, body, joints, fingers, target, attempts, max_iterations)
        else:
            solution = solve_ik(o, baseline, robot_id, ee, target, joints)
        if backend == 'curobo' and solution is None:
            result.update(status='no_solution_found', attempts=1, backend='curobo',
                          joint_positions={}, images=[])
            if target_id is None:
                self.results.append(result)
            return result
        data = baseline
        joint_limits_satisfied = True
        # Apply the exact cuRobo solution. Never refine or clamp it with local IK.
        for name, value in (solution['joints'] if solution is not None else {}).items():
            index = o.model.joint(robot_joint(scoped_id(o.env, robot_id, name))).id
            if index not in joints:
                raise ValueError('cuRobo returned a joint outside the selected chain')
            if o.model.jnt_limited[index] and not o.model.jnt_range[index, 0] <= value <= o.model.jnt_range[index, 1]:
                joint_limits_satisfied = False
            data.qpos[o.model.jnt_qposadr[index]] = value
        mujoco.mj_forward(o.model, data)
        position, quaternion = self._pose(o.model, data, body)
        pe, re = self._error(position, quaternion, target_p, target_q)
        position_error, orientation_error = float(np.linalg.norm(pe)), float(np.linalg.norm(re))
        reached = position_error <= position_tol and orientation_error <= orientation_tol
        contacts, allowed = self._contacts(data, fingers, target.get('contact_body_id'))
        if solution is None:
            solution = dict(solver_success=bool(reached), feasible=not contacts,
                            collision_status='no_valid_solution' if contacts else 'clear')
        status = ('collision_blocked' if contacts else 'reachable' if reached and solution['feasible'] and joint_limits_satisfied
                  else 'no_solution_found')
        limits = np.array([o.model.jnt_range[j] for j in joints]).reshape(-1, 2)
        values = {o.model.joint(j).name: float(data.qpos[o.model.jnt_qposadr[j]]) for j in joints}
        margins = {o.model.joint(j).name: float(min(data.qpos[o.model.jnt_qposadr[j]] - lo, hi - data.qpos[o.model.jnt_qposadr[j]]))
                   for j, (lo, hi) in zip(joints, limits) if o.model.jnt_limited[j]}
        result.update(status=status, attempts=used_attempts, backend=backend, joint_positions=values,
            backend_success=solution['solver_success'], backend_feasible=solution['feasible'],
            backend_collision_status=solution['collision_status'],
            joint_limits_satisfied=joint_limits_satisfied,
            joint_units={o.model.joint(j).name: 'm' if o.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_SLIDE else 'rad' for j in joints},
            joint_limit_margins=margins, position_error_m=position_error, orientation_error_rad=orientation_error,
            achieved_pose_world=pose_dict(position, quaternion), collisions=contacts, allowed_contacts=allowed,
            gripper_opening_m=opening)
        cameras = [scene_camera(f'camera_{i}') for i in (1, 2, 3)]
        result.update(o.spatial.render(data, cameras, markers=[(target_p, target_q, 'target'), (position, quaternion, 'achieved')]))
        if target_id is None:
            self.results.append(result)
        return result
