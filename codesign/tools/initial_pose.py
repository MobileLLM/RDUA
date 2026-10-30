"""Bounded, reproducible initial-pose recovery using the submission contact check."""
import mujoco
import numpy as np
from byorobotsim.sim.engines.base.naming import robot_joint
from .scene import scoped_id


def find_initial_pose(env, contacts, seed, max_attempts=2048):
    """Return per-instance arm poses, or None. Never modify the live candidate.

    Keep grippers and passive joints at their reset values. Test all robots together
    so workspace, self, and inter-robot contacts use the same acceptance policy.
    """
    model = env.runtime.model
    data = mujoco.MjData(model)
    mujoco.mj_copyData(data, model, env.runtime.data)
    joints = []
    for rid, robot in env.robots.items():
        fingers = {name for control in robot.gripper_controls.values() for name in control.open_targets}
        for joint in robot.joints:
            if joint.type == 'fixed' or joint.id in fingers or not joint.control.motorized:
                continue
            index = model.joint(robot_joint(scoped_id(env, rid, joint.id))).id
            if model.jnt_limited[index]:
                lo, hi = model.jnt_range[index]
            elif model.jnt_type[index] == mujoco.mjtJoint.mjJNT_HINGE:
                lo, hi = -np.pi, np.pi
            else:
                continue
            joints.append((rid, joint.id, int(model.jnt_qposadr[index]), lo, hi))
    if not joints:
        return None
    addresses = [j[2] for j in joints]
    lower, upper = np.array([(j[3], j[4]) for j in joints]).T
    original = data.qpos[addresses].copy()
    best = np.clip(original, lower, upper)
    best_score = float('inf')
    rng = np.random.default_rng(seed)
    for attempt in range(max_attempts):
        if attempt == 0:
            values = (lower + upper) / 2
        elif attempt % 4 == 0:
            values = rng.uniform(lower, upper)
        else:
            # Local improvement helps long chains; global samples escape traps.
            scale = (.05, .15, .4)[attempt % 3]
            values = np.clip(best + rng.normal(size=len(joints)) * (upper - lower) * scale, lower, upper)
        data.qpos[addresses] = values
        collisions = contacts(model, data)
        if not collisions:
            poses = {rid: {} for rid in env.robots}
            for (rid, name, address, _, _) in joints:
                poses[rid][name] = float(data.qpos[address])
            # MuJoCo and the constructor's FCL check have different contact
            # policies. A recovered scene pose must also survive reconstruction.
            from byorobotsim.sim.core import JointPose
            rejected = False
            for rid, robot in env.robots.items():
                positions = {}
                for joint in robot.joints:
                    if joint.type == 'fixed':
                        continue
                    index = model.joint(robot_joint(scoped_id(env, rid, joint.id))).id
                    positions[joint.id] = float(data.qpos[model.jnt_qposadr[index]])
                if robot.check_collisions(JointPose(positions), calculate_clearance=False).contacts:
                    rejected = True
                    break
            if rejected:
                continue
            return poses
        score = sum(c['penetration_m'] for c in collisions)
        if score < best_score:
            best_score, best = score, values.copy()
    return None


def recover_self_collision(robot, pose, seed, max_attempts=2048):
    """Repair a pose before runtime construction, using its exact FCL validator."""
    from byorobotsim.sim.core import JointPose

    report = robot.check_collisions(pose, calculate_clearance=False)
    if not report.contacts:
        return pose
    fingers = {name for control in robot.gripper_controls.values() for name in control.open_targets}
    joints = [joint for joint in robot.joints if joint.type != 'fixed'
              and joint.control.motorized and joint.id not in fingers
              and (joint.control.position_limits is not None or joint.type == 'revolute')]
    if not joints:
        return None
    bounds = np.array([joint.control.position_limits or (-np.pi, np.pi) for joint in joints])
    lower, upper = bounds.T
    best = np.clip([pose.positions_rad[joint.id] for joint in joints], lower, upper)
    best_score = float('inf')
    rng = np.random.default_rng(seed)
    for attempt in range(max_attempts):
        if attempt == 0:
            values = best.copy()
        elif attempt % 4 == 0:
            values = rng.uniform(lower, upper)
        else:
            values = np.clip(best + rng.normal(size=len(joints)) * (upper - lower)
                             * (.05, .15, .4)[attempt % 3], lower, upper)
        positions = dict(pose.positions_rad)
        positions.update((joint.id, float(value)) for joint, value in zip(joints, values))
        candidate = JointPose(positions)
        report = robot.check_collisions(candidate, calculate_clearance=False)
        if not report.contacts:
            return candidate
        score = sum(contact.penetration_depth_m for contact in report.contacts)
        if score < best_score:
            best_score, best = score, values.copy()
    return None
