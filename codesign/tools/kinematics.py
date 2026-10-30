"""Optional scene-aware cuRobo IK; MuJoCo independently verifies endpoints."""
from tempfile import TemporaryDirectory
from pathlib import Path
from uuid import uuid4
import mujoco
import trimesh
import numpy as np
from codesign.targets import target_tolerances
from byorobotsim.sim.engines.base.naming import robot_joint, robot_link
from .scene import scoped_id, matrix


def register_design(owner, env, directory):
    url = getattr(owner.args, 'manipulation_url', None)
    registrations = {}
    if not url:
        return registrations
    from manipulation_tools.client import Client
    from controller.tools.manipulation.preparation import export_robot
    client = Client(url)
    model, data = env.runtime.model, env.runtime.data
    for index, (rid, robot) in enumerate(env.robots.items()):
        folder = directory / f'kinematics_{index:03d}'
        folder.mkdir()
        export_robot(robot, folder)
        fingers = {name for control in robot.gripper_controls.values() for name in control.open_targets}
        movable = [j.id for j in robot.joints if j.type != 'fixed']
        active = [j.id for j in robot.joints if j.type != 'fixed' and j.id not in fingers and j.control.motorized]
        if not active:
            continue
        values = {name: float(data.qpos[model.joint(robot_joint(scoped_id(env, rid, name))).qposadr[0]]) for name in movable}
        for ee in robot.gripper_controls:
            tool = robot.module_links.get((ee, 'world'))
            if tool is None:
                raise ValueError(f'No calibrated tool root for {rid}/{ee}')
            profile = robot.voxel.modules[ee].profile
            spec = dict(asset_root=str(folder.resolve()), urdf='robot.urdf', base_link=robot.root_link,
                tool_link=tool, gripper_id=profile, active_joints=active,
                locked_joints={n: values[n] for n in movable if n not in active},
                default_joints={n: values[n] for n in active},
                tool_from_grasp=dict(position=[0, 0, .13], quaternion_wxyz=[1, 0, 0, 0]),
                collision_exclusions=sorted(sorted(pair) for pair in robot.excluded_collision_pairs))
            record = client.register(**spec)
            client.wait_ready(record['kinematics_id'], timeout=60)
            registrations[f'{rid}/{ee}'] = dict(kinematics_id=record['kinematics_id'], gripper_id=profile,
                                               active_joints=active, registration=spec)
    return registrations


def collision_scene(owner, data, robot_id, directory):
    """Freeze collision geometry in the resolved target state, excluding this robot.

    Keep separate mesh components (no scene-wide convex hull) so cabinet/drawer
    interiors remain open. A single mesh avoids the service's 128-obstacle limit.
    Planes become solid boxes covering a conservative bound on robot reach.
    """
    from .geometry import geom_mesh
    robot = owner.env.robots[robot_id]
    bodies = {owner.model.body(robot_link(scoped_id(owner.env, robot_id, link.id))).id
              for link in robot.links}
    robot_geoms = [g for g in range(owner.model.ngeom) if int(owner.model.geom_bodyid[g]) in bodies]
    reach = 1. + sum(np.linalg.norm(owner.model.body_pos[b]) for b in bodies)
    reach += max((np.linalg.norm(owner.model.geom_pos[g]) + owner.model.geom_rbound[g]
                  for g in robot_geoms), default=0.)
    reach += 2 * sum(np.linalg.norm(owner.model.jnt_pos[j]) for j in range(owner.model.njnt)
                     if int(owner.model.jnt_bodyid[j]) in bodies)
    for joint in range(owner.model.njnt):
        if int(owner.model.jnt_bodyid[joint]) in bodies and owner.model.jnt_type[joint] == mujoco.mjtJoint.mjJNT_SLIDE:
            if not owner.model.jnt_limited[joint]:
                raise ValueError('Collision scene requires bounded robot prismatic joints')
            reach += max(abs(owner.model.jnt_range[joint]))
    root = owner.model.body(robot_link(scoped_id(owner.env, robot_id, robot.root_link))).id
    meshes = []
    for geom in range(owner.model.ngeom):
        if int(owner.model.geom_bodyid[geom]) in bodies:
            continue
        if not (owner.model.geom_contype[geom] or owner.model.geom_conaffinity[geom]):
            continue
        if owner.model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_PLANE:
            rotation = data.geom_xmat[geom].reshape(3, 3)
            local_base = rotation.T @ (data.xpos[root] - data.geom_xpos[geom])
            depth = max(.1, reach - local_base[2])
            mesh = trimesh.creation.box(extents=[2 * reach, 2 * reach, depth])
            transform = np.eye(4)
            transform[:3, :3] = rotation
            transform[:3, 3] = data.geom_xpos[geom] + rotation @ [local_base[0], local_base[1], -depth / 2]
            mesh.apply_transform(transform)
            meshes.append(mesh)
        else:
            meshes.append(geom_mesh(owner.model, data, geom))
    if not meshes:
        return []
    path = Path(directory) / 'scene.obj'
    trimesh.util.concatenate(meshes).export(path)
    return [dict(name='target_scene', kind='mesh', asset_root=str(path.parent.resolve()),
                 mesh=path.name, pose=dict(position=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0]))]


def solve_ik(owner, data, robot_id, end_effector_id, target, joints):
    """Solve in cuRobo with the target scene loaded before optimization.

    No numerical local fallback is permitted. Lock all joints outside this tool's
    chain to the exact target-state values, including the requested finger opening.
    """
    from manipulation_tools.client import Client
    url = getattr(owner.args, 'manipulation_url', None)
    if not url:
        raise ValueError('Collision-aware cuRobo IK requires --manipulation-url')
    record = owner.kinematics.get(f'{robot_id}/{end_effector_id}')
    if not record:
        raise ValueError(f'No cuRobo registration for {robot_id}/{end_effector_id}')
    client = Client(url)
    robot = owner.env.robots[robot_id]
    active, locked, current = [], {}, {}
    for joint in robot.joints:
        if joint.type == 'fixed':
            continue
        index = owner.model.joint(robot_joint(scoped_id(owner.env, robot_id, joint.id))).id
        value = float(data.qpos[owner.model.jnt_qposadr[index]])
        if index in joints:
            active.append(joint.id)
            current[joint.id] = value
        else:
            locked[joint.id] = value
    if not active:
        raise ValueError('cuRobo IK requires an actuated end-effector chain')
    spec = dict(record['registration'], active_joints=active, locked_joints=locked, default_joints=current)
    registered = client.register(**spec)
    identity = registered['kinematics_id']
    ready = client.wait_ready(identity, timeout=60)
    if ready['collision_ready'] is not True:
        raise RuntimeError('cuRobo robot collision geometry is incomplete')
    root = owner.model.body(robot_link(scoped_id(owner.env, robot_id, robot.root_link))).id
    placement = dict(position=data.xpos[root].tolist(), quaternion_wxyz=data.xquat[root].tolist())
    pose = target['pose_world']
    q = pose['quaternion_wxyz']
    tool_pose = dict(position=(np.asarray(pose['position_m']) - matrix(q) @ [0, 0, .13]).tolist(), quaternion_wxyz=q)
    session_id = uuid4().hex
    position_tol, orientation_tol = target_tolerances(target)
    with TemporaryDirectory(prefix='ik_scene_', dir=owner.output) as directory:
        scene = client.scene(session_id=session_id, obstacles=collision_scene(owner, data, robot_id, directory))
        scene_id = scene['scene_id']
        try:
            result = client.ik(kinematics_id=identity, gripper_id=record['gripper_id'],
                targets=[tool_pose], current_joints=current, world_from_base=placement,
                scene_id=scene_id, session_id=session_id, seed=owner.args.seed,
                return_best_effort=True, position_tolerance_m=position_tol, rotation_tolerance_rad=orientation_tol)
            if result['scene_id'] != scene_id or len(result['solutions']) != 1:
                raise RuntimeError('cuRobo returned an unexpected scene or solution count')
            row = result['solutions'][0]
            candidate = row.get('best_effort')
            if not row['success'] and candidate is None:
                return None
            if row['self_collision_check'] != 'enabled':
                raise RuntimeError('cuRobo returned a solution without collision avoidance')
            collision_status = candidate['collision_status'] if candidate is not None else row['collision_status']
            feasible = candidate['feasible'] if candidate is not None else row['success']
            if collision_status not in ('clear', 'no_valid_solution') or (feasible and collision_status != 'clear'):
                raise RuntimeError('cuRobo returned a solution without collision avoidance')
            values = candidate['joints'] if candidate is not None else row['joints']
            if set(values) != set(active) or not np.isfinite(list(values.values())).all():
                raise RuntimeError('cuRobo returned incomplete or nonfinite joints')
            return dict(joints=values, solver_success=row['success'], feasible=feasible,
                        collision_status=collision_status)
        finally:
            client.delete_scene(scene_id, session_id=session_id)
