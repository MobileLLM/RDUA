"""Export candidate 12, call the server, and render independent MuJoCo FK checks.

Run with the repository simulation Python (3.13); the server uses its own 3.12 environment.
"""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'manipulation_tools/src'))
os.environ.setdefault('MUJOCO_GL', 'egl')
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
from manipulation_tools.client import Client


def write(path, value):
    path.write_text(json.dumps(value, indent=4, allow_nan=False)+'\n')


def pose(position, rotation):
    x, y, z, w = Rotation.from_matrix(rotation).as_quat()
    return {'position': np.asarray(position).tolist(), 'quaternion_wxyz': [float(w), float(x), float(y), float(z)]}


def origin(element, transform):
    p, q = transform
    w, x, y, z = q
    ET.SubElement(element, 'origin', xyz=' '.join(map(str, p)),
        rpy=' '.join(map(str, Rotation.from_quat([x, y, z, w]).as_euler('xyz'))))


def export_robot(robot, directory):
    root = ET.Element('robot', name='workstation_candidate_12')
    (directory/'meshes').mkdir(parents=True, exist_ok=True)
    for name, mesh in robot.meshes.items():
        trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=False).export(
            directory/'meshes'/f'{name}.obj', include_normals=True)
    for link in robot.links:
        node = ET.SubElement(root, 'link', name=link.id)
        for tag, geometries in [('visual', link.visuals), ('collision', link.collisions)]:
            for item in geometries:
                element = ET.SubElement(node, tag, name=item.id)
                origin(element, item.transform)
                geometry = ET.SubElement(element, 'geometry')
                if item.shape == 'mesh':
                    ET.SubElement(geometry, 'mesh', filename=f'meshes/{item.mesh}.obj')
                elif item.shape == 'box':
                    ET.SubElement(geometry, 'box', size=' '.join(str(2*v) for v in item.size))
                elif item.shape == 'sphere':
                    ET.SubElement(geometry, 'sphere', radius=str(item.size[0]))
                elif item.shape == 'cylinder':
                    ET.SubElement(geometry, 'cylinder', radius=str(item.size[0]), length=str(2*item.size[1]))
                else:
                    raise ValueError(f'unsupported robot geometry: {item.shape}')
                if tag == 'visual':
                    material = ET.SubElement(element, 'material', name=f'{item.id}_material')
                    ET.SubElement(material, 'color', rgba=' '.join(map(str, item.rgba)))
    for joint in robot.joints:
        node = ET.SubElement(root, 'joint', name=joint.id, type=joint.type)
        ET.SubElement(node, 'parent', link=joint.parent_link)
        ET.SubElement(node, 'child', link=joint.child_link)
        origin(node, joint.origin)
        if joint.type != 'fixed':
            ET.SubElement(node, 'axis', xyz=' '.join(map(str, joint.axis)))
            lo, hi = joint.control.position_limits
            ET.SubElement(node, 'limit', lower=str(lo), upper=str(hi), effort=str(joint.control.max_effort), velocity='4')
    ET.indent(root, space='    ')
    ET.ElementTree(root).write(directory/'robot.urdf', encoding='unicode')


def geom_mesh(model, data, index):
    import mujoco
    kind, size = model.geom_type[index], model.geom_size[index]
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        mesh = trimesh.creation.box(extents=2*size)
    elif kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        mesh = trimesh.creation.icosphere(subdivisions=2, radius=size[0])
    elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        mesh = trimesh.creation.cylinder(radius=size[0], height=2*size[1], sections=32)
    elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
        mesh = trimesh.creation.capsule(radius=size[0], height=2*size[1])
    elif kind == mujoco.mjtGeom.mjGEOM_MESH:
        mid = model.geom_dataid[index]
        v, nv = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
        f, nf = model.mesh_faceadr[mid], model.mesh_facenum[mid]
        mesh = trimesh.Trimesh(vertices=model.mesh_vert[v:v+nv], faces=model.mesh_face[f:f+nf], process=False)
    else:
        raise ValueError(f'unsupported scene geometry: {kind}')
    transform = np.eye(4)
    transform[:3, :3] = data.geom_xmat[index].reshape(3, 3)
    transform[:3, 3] = data.geom_xpos[index]
    mesh.apply_transform(transform)
    return mesh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:18765')
    parser.add_argument('--output', type=Path, default=ROOT/'manipulation_tools/data/validation/workstation_server')
    parser.add_argument('--export-only', action='store_true')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    from byorobotsim.envs.task.registry import TASK_REGISTRY
    from byorobotsim.sim import SimulationConfig
    from byorobotsim.sim.gym import RobotGymnasiumConfig
    import mujoco
    from PIL import Image, ImageDraw
    candidate = ROOT/'codesign/baseline/candidates/workstation_assistant/layout01__style01/0012'
    cls = next(t for t in TASK_REGISTRY['workstation_assistant'] if t.TASK_ID == 'put_phone_on_stand')
    task = cls(robot_path=candidate/'robot.yaml', mount_path=candidate/'mount.yaml', workspace_layout='layout01', workspace_style='style01',
        sim_config=SimulationConfig(headless=True), gym_config=RobotGymnasiumConfig(enable_visual=False, allow_privileged_obs=True))
    try:
        observation, _ = task.reset(seed=0)
        model, data, robot = task.runtime.model, task.runtime.data, task.robot
        bundle = output/'bundle'
        bundle.mkdir(exist_ok=True)
        export_robot(robot, bundle)
        body = model.body('robot/'+robot.root_link).id
        world_from_base = pose(data.xpos[body], data.xmat[body].reshape(3, 3))
        active = [j.id for j in robot.joints if j.type != 'fixed' and j.control.coordinate_type == 'angular']
        current = {name: float(data.qpos[model.joint('robot/'+name).qposadr[0]]) for name in active}
        locked = {j.id: float(data.qpos[model.joint('robot/'+j.id).qposadr[0]]) for j in robot.joints if j.type == 'prismatic'}
        meshes, phone = [], []
        count = 0
        for i in range(model.ngeom):
            if not model.geom_contype[i] and not model.geom_conaffinity[i]:
                continue
            name = model.body(model.geom_bodyid[i]).name
            if name.startswith('robot/'):
                continue
            mesh = geom_mesh(model, data, i)
            meshes.append(mesh)
            count += 1
            if name == 'workspace/object/phone/object':
                phone.append(mesh.copy())
        trimesh.util.concatenate(meshes).export(bundle/'workstation.obj')
        object_pose = {'position': observation['privileged_obs']['object_position_m'].tolist(),
                       'quaternion_wxyz': observation['privileged_obs']['object_quaternion_wxyz'].tolist()}
        phone_mesh = trimesh.util.concatenate(phone)
        phone_mesh.apply_translation(-np.array(object_pose['position']))
        points, _ = trimesh.sample.sample_surface(phone_mesh, 2048, seed=42)
        registration = json.loads((ROOT/'manipulation_tools/data/grippers/generated/gloria_m/registration.json').read_text())
        mount = np.array(registration['frames']['T_tool_grasp'])
        spec = dict(asset_root=str(bundle.resolve()), urdf='robot.urdf', base_link=robot.root_link, tool_link='hand__tool0', gripper_id='gloria_m', active_joints=active,
            locked_joints=locked, default_joints=current, tool_from_grasp=pose(mount[:3, 3], mount[:3, :3]),
            collision_exclusions=[sorted(pair) for pair in sorted(robot.excluded_collision_pairs, key=lambda p: sorted(p))])
        config = bundle/'robot.yaml'
        config.write_text(yaml.safe_dump(spec | {'asset_root': '.'}, sort_keys=False, indent=4))
        tool = model.body('robot/hand__tool0').id
        initial_tool = pose(data.xpos[tool], data.xmat[tool].reshape(3, 3))
        # A task-relevant pregrasp 20 cm above the phone, with downward-facing fingers.
        pregrasp = {'position': (np.array(object_pose['position'])+[0, 0, .20]).tolist(), 'quaternion_wxyz': [0., 1., 0., 0.]}
        inputs = {'registration': spec, 'world_from_base': world_from_base, 'initial_tool': initial_tool,
                  'pregrasp': pregrasp, 'object_pose': object_pose, 'scene_collision_geometries': count, 'points': points.tolist()}
        write(output/'inputs.json', inputs)
        if args.export_only:
            print(output)
            return
        client = Client(args.url, read_timeout=305)
        calls = []
        def call(label, method, **payload):
            started = time.monotonic()
            result = method(**payload)
            calls.append({'operation': label, 'input': payload, 'output': asdict(result), 'wall_seconds': time.monotonic()-started})
            write(output/'transcript.json', calls)
            return result
        record = call('register', client.register_file, config_path=str(config))
        ready = client.wait_ready(record['kinematics_id'])
        write(output/'registration.json', asdict(ready))
        scene = call('scene', client.scene, session_id='candidate12-demo', obstacles=[
            {'name': 'workstation_reset_scene', 'kind': 'mesh', 'asset_root': str(bundle.resolve()), 'mesh': 'workstation.obj'}])
        common = dict(kinematics_id=record['kinematics_id'], gripper_id='gloria_m', current_joints=current, world_from_base=world_from_base)
        free = call('ik_without_scene', client.ik, **common, targets=[initial_tool, pregrasp])
        clear = call('ik_workstation', client.ik, **common, targets=[initial_tool, pregrasp], scene_id=scene['scene_id'], session_id='candidate12-demo')
        blocked_scene = call('scene_blocked', client.scene, session_id='candidate12-blocked', obstacles=[
            {'name': 'workstation_reset_scene', 'kind': 'mesh', 'asset_root': str(bundle.resolve()), 'mesh': 'workstation.obj'},
            {'name': 'blocking_box', 'kind': 'box', 'pose': initial_tool, 'dimensions': [.6, .6, .6]}])
        blocked = call('ik_blocked', client.ik, **common, targets=[initial_tool], scene_id=blocked_scene['scene_id'], session_id='candidate12-blocked')
        again = call('ik_scene_reset', client.ik, **common, targets=[initial_tool])
        for gripper in ('franka_panda', 'gloria_m'):
            call('grasps_'+gripper, client.grasps, gripper_id=gripper, points=points.tolist(), num_grasps=16, top_k=8)
        combined = call('reachable_grasps', client.reachable_grasps, **common, points=points.tolist(), world_from_object=object_pose,
            scene_id=scene['scene_id'], session_id='candidate12-demo', num_grasps=32, top_k=16)
        verification = []
        images = []
        renderer = mujoco.Renderer(model, height=600, width=900)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = (np.array(world_from_base['position']) + np.array(object_pose['position'])) / 2
        camera.distance, camera.azimuth, camera.elevation = 1.7, 45, -25
        for label, result in [('scene-free', free), ('workstation', clear), ('blocked', blocked)]:
            for row in result['solutions']:
                if row['success']:
                    for name, value in row['joints'].items():
                        data.qpos[model.joint('robot/'+name).qposadr[0]] = value
                    mujoco.mj_forward(model, data)
                    target = [initial_tool, pregrasp][row['index']]
                    position_error = float(np.linalg.norm(data.xpos[tool]-target['position']))
                    w, x, y, z = target['quaternion_wxyz']
                    rotation_error = float((Rotation.from_matrix(data.xmat[tool].reshape(3, 3)).inv()*Rotation.from_quat([x, y, z, w])).magnitude())
                    verification.append({'case': label, 'index': row['index'], 'position_error_m': position_error, 'rotation_error_rad': rotation_error})
                    if position_error > .005 or rotation_error > .05:
                        raise AssertionError('independent simulator FK differs from server target')
                renderer.update_scene(data, camera)
                if label == 'blocked':
                    geom = renderer.scene.geoms[renderer.scene.ngeom]
                    w, x, y, z = initial_tool['quaternion_wxyz']
                    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX, np.array([.3, .3, .3]),
                        np.array(initial_tool['position']), Rotation.from_quat([x, y, z, w]).as_matrix().ravel(), np.array([1., .1, .1, .4], dtype=np.float32))
                    renderer.scene.ngeom += 1
                image = Image.fromarray(renderer.render())
                ImageDraw.Draw(image).text((15, 15), f'{label} / target {row["index"]}: success={row["success"]}, collision={row["collision_status"]}', fill='black', stroke_width=0)
                image.save(output/f'{label}_{row["index"]}.png')
                images.append(image)
        renderer.close()
        images[0].save(output/'demo.gif', save_all=True, append_images=images[1:], duration=1800, loop=0)
        write(output/'summary.json', {'candidate': str(candidate.relative_to(ROOT)), 'task': 'put_phone_on_stand',
            'scene_collision_geometries': count, 'independent_fk': verification,
            'scene_free_success': [r['success'] for r in free['solutions']], 'scene_success': [r['success'] for r in clear['solutions']],
            'blocked_success': [r['success'] for r in blocked['solutions']], 'scene_reset_success': [r['success'] for r in again['solutions']],
            'reachable_pairs': len(combined['pairs']), 'limitations': ['Configuration IK only; no trajectory or task execution',
            'Fitted robot spheres against a frozen scene mesh', 'Target contact and approach remain unchecked for generated grasps']})
        print((output/'summary.json').read_text())
    finally:
        task.close()


if __name__ == '__main__':
    main()
