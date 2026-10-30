"""Resolve authored poses in isolated task states; never mutate the live simulator."""
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from codesign.targets import load_task_targets, target_tolerances, candidate_poses
from byorobotsim.sim.engines.base.naming import workspace_object, workspace_articulation
from .scene import compose, entity_body, matrix, pose_dict, region_pose


def copy_data(owner):
    data = mujoco.MjData(owner.model)
    mujoco.mj_copyData(data, owner.model, owner.data)
    return data


def catalog(owner):
    return load_task_targets(owner.args.task, workspace_type=owner.task_document['workspace_type'], suite=owner.args.suite)


def state_joint(owner, state):
    for name in (workspace_object(state['entity_id'], state['joint_id']),
                 workspace_articulation(state['entity_id'], state['joint_id'])):
        index = mujoco.mj_name2id(owner.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if index >= 0:
            return index
    raise ValueError(f'Unknown articulation: {state}')


def resolve_target(owner, target_id, candidate_index=0):
    target = next((t for t in owner.targets['targets'] if t['id'] == target_id), None)
    if target is None:
        raise ValueError(f'Unknown target: {target_id}')
    poses = candidate_poses(target)
    if type(candidate_index) is not int or not 0 <= candidate_index < len(poses):
        raise ValueError(f'Invalid candidate index: {candidate_index}')
    pose = poses[candidate_index]
    data = copy_data(owner)
    for state in target.get('scene_state', []):
        joint = state_joint(owner, state)
        data.qpos[owner.model.jnt_qposadr[joint]] = np.interp(state['fraction'], [0, 1], owner.model.jnt_range[joint])
    mujoco.mj_forward(owner.model, data)
    frame = target['frame']
    body = entity_body(owner, frame['entity_id'], frame.get('link_id'))
    p, q = data.xpos[body].copy(), data.xquat[body].copy()
    interaction_opening = None
    if frame.get('interaction'):
        from codesign.targets.fixtures import interaction_pose
        offset, orientation, interaction_opening = interaction_pose(owner.workspace, frame['entity_id'], frame['link_id'], frame['interaction'])
        p, q = compose(p, q, offset, orientation)
    if frame.get('collision_name'):
        item = owner.workspace.articulations[frame['entity_id']]
        origin = ET.parse(item.source.sapien_path).find(f"link[@name='{frame['link_id']}']/collision[@name='{frame['collision_name']}']/origin")
        offset = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ') * item.source.scale
        p += matrix(q) @ offset
    recipe = target.get('object_state')
    if recipe:
        if recipe['kind'] == 'spawn':
            obj = next(x for x in owner.task_document['scenario']['objects'] if x['id'] == frame['entity_id'])
            region = obj['placement']['region']
            initial_p, initial_q = region_pose(owner, owner.data, region)
            moved_p, moved_q = region_pose(owner, data, region)
            local_p = matrix(initial_q).T @ (owner.data.xpos[body] - initial_p)
            local_q = np.empty(4)
            mujoco.mju_mulQuat(local_q, initial_q * [1, -1, -1, -1], owner.data.xquat[body])
            p, q = compose(moved_p, moved_q, local_p, local_q)
        else:
            rp, rq = region_pose(owner, data, recipe['region_id'])
            p, q = compose(rp, rq, recipe['position_m'], recipe['quaternion_wxyz'])
        joint = owner.model.body_jntadr[body]
        if joint < 0 or owner.model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError('Object placement requires free joint')
        address = owner.model.jnt_qposadr[joint]
        data.qpos[address:address + 7] = np.r_[p, q]
        mujoco.mj_forward(owner.model, data)
    p, q = compose(p, q, pose['position_m'], pose['quaternion_wxyz'])
    opening = target.get('opening_m', .07)
    if interaction_opening is not None and opening != 0:
        opening = interaction_opening
    position_tol, orientation_tol = target_tolerances(target)
    return data, dict(candidate_index=candidate_index, candidate_count=len(poses), position_error_tol=position_tol, orientation_error_tol=orientation_tol, target_id=target_id, pose_world=pose_dict(p, q), requested_opening_m=opening,
                     compatibility='within_nominal_opening' if opening <= .07 else 'exceeds_nominal_opening',
                     annotation_status=target.get('verification', 'unverified'), contact_body_id=body,
                     scene_state=target.get('scene_state', []))
