"""Validate native Gloria inference, exported frames, and a standalone pinch/lift.

The simulated grasp is a prescribed centered pinch, independent of generated
pose ranking; it measures the asset/joint mapping, not learned grasp quality.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
import yourdfpy

from manipulation_tools.server.config import load_paths
from manipulation_tools.preprocessing.gloria import JOINT_MAP, T_GRASP_BASE, link_transforms, sha256, transform


def check_frames(bundle: Path, manifest: dict) -> float:
    native = yourdfpy.URDF.load(bundle / 'gripper.urdf', load_meshes=False, build_scene_graph=True)
    mounted = yourdfpy.URDF.load(bundle / 'mounted.urdf', load_meshes=False, build_scene_graph=True)
    raw = json.loads((bundle / 'registration.json').read_text())
    if not np.allclose(np.array(raw['frames']['T_grasp_tool']) @ np.array(raw['frames']['T_tool_grasp']), np.eye(4)):
        raise AssertionError('Tool/grasp transforms are not inverses')
    errors = []
    for fraction in (0., .5, 1.):
        cfg = {name: (1-fraction)*manifest['grip']['open'][name] + fraction*manifest['grip']['closed'][name]
               for name in JOINT_MAP.values()}
        native.update_cfg({k: cfg[v] for k, v in JOINT_MAP.items()})
        mounted.update_cfg(cfg)
        expected = link_transforms(manifest, cfg)
        for link in manifest['links']:
            errors.append(np.abs(native.get_transform(link, 'base_link') - expected[link]).max())
            errors.append(np.abs(T_GRASP_BASE @ native.get_transform(link, 'base_link')
                                 - np.array(raw['frames']['T_grasp_adapter']) @ mounted.get_transform(link, 'adapter')).max())
    error = float(max(errors))
    if error > 1e-8:
        raise AssertionError(f'Exported FK mismatch: {error}')
    return error


def check_geometry(bundle: Path) -> dict:
    config = json.loads((bundle / 'config.json').read_text())
    distances = {}
    for state, extents_key, center_key in (('open', 'extents', 'offset'), ('half', 'extents2', 'offset2')):
        mesh = trimesh.load(bundle / f'collision_{state}.obj', force='mesh')
        transform = np.eye(4)
        transform[:3, 3] = config['sweep_volume'][center_key]
        # Inset intended boundary contact by 10 micrometres per side.
        inner = trimesh.creation.box(extents=np.array(config['sweep_volume'][extents_key]) - 2e-5, transform=transform)
        manager = trimesh.collision.CollisionManager()
        manager.add_object('gloria', mesh)
        if manager.in_collision_single(inner):
            raise AssertionError(f'{state} sweep volume penetrates gripper geometry')
        distances[state] = float(manager.min_distance_single(inner))
    for name in ('gripper.urdf', 'mounted.urdf'):
        for mesh in ET.parse(bundle / name).iter('mesh'):
            path = (bundle / mesh.get('filename')).resolve()
            if not path.is_relative_to(bundle) or not path.is_file():
                raise AssertionError('Exported URDF is not self-contained')
    return {'inner_boxes_collision_free': True, 'inset_clearance_m': distances, 'urdf_meshes_self_contained': True}


def simulate(bundle: Path, output: Path, render: bool) -> dict:
    os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco
    manifest = json.loads((bundle / 'manifest.json').read_text())
    registration = json.loads((bundle / 'registration.json').read_text())
    config = json.loads((bundle / 'config.json').read_text())
    root = ET.Element('mujoco', model='gloria_asset_pinch_test')
    ET.SubElement(root, 'compiler', angle='radian')
    ET.SubElement(root, 'option', timestep='.001', gravity='0 0 -9.81', iterations='100', integrator='implicitfast')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='640', offheight='480')
    default = ET.SubElement(root, 'default')
    ET.SubElement(default, 'geom', friction='0.8 0.005 0.0001', solref='0.005 1', condim='4')
    assets = ET.SubElement(root, 'asset')
    for name, data in manifest['links'].items():
        if 'mesh' in data:
            # MuJoCo accepts OBJ/STL; use the self-contained copies directly.
            ET.SubElement(assets, 'mesh', name=name, file=str((bundle / data['mesh']).resolve()))
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='0 -1 2', dir='0 0 -1')
    ET.SubElement(world, 'geom', name='table', type='plane', size='.3 .3 .01', rgba='.8 .8 .8 1')
    object_body = ET.SubElement(world, 'body', name='object', pos='0 0 .013')
    ET.SubElement(object_body, 'freejoint', name='object_free')
    ET.SubElement(object_body, 'geom', name='object_geom', type='box', size='.0175 .01 .0125', mass='.03', rgba='.2 .65 .3 1')
    W_G = np.eye(4); W_G[:3, :3] = np.diag([1., -1., -1.])
    W_G[:3, 3] = np.array([0., 0., .013]) - W_G[:3, :3] @ np.array(config['fingertip'])
    W_A = W_G @ np.array(registration['frames']['T_grasp_adapter'])
    def pose_attributes(T):
        x, y, z, w = Rotation.from_matrix(T[:3, :3]).as_quat()
        return {'pos': ' '.join(map(str, T[:3, 3])), 'quat': ' '.join(map(str, [w, x, y, z]))}
    ET.SubElement(world, 'body', name='mount_target', mocap='true', **pose_attributes(W_A))
    bodies = {'adapter': ET.SubElement(world, 'body', name='adapter', **pose_attributes(W_A))}
    ET.SubElement(bodies['adapter'], 'freejoint', name='fixture_free')
    equality = ET.SubElement(root, 'equality')
    ET.SubElement(equality, 'weld', body1='mount_target', body2='adapter', solref='.002 1')
    for joint in manifest['joints']:
        bodies[joint['child']] = ET.SubElement(bodies[joint['parent']], 'body', name=joint['child'], **pose_attributes(transform(joint['origin'])))
        if joint['type'] == 'prismatic':
            ET.SubElement(bodies[joint['child']], 'joint', name=joint['id'], type='slide',
                          axis=' '.join(map(str, joint['axis'])), range=' '.join(map(str, joint['limits_m'])),
                          damping=str(manifest['controller']['damping']))
    for name, data in manifest['links'].items():
        ixx, ixy, ixz, iyy, iyz, izz = data['inertia_kg_m2']
        ET.SubElement(bodies[name], 'inertial', mass=str(data['mass_kg']),
                      pos=' '.join(map(str, data['center_of_mass_m'])), fullinertia=' '.join(map(str, [ixx, iyy, izz, ixy, ixz, iyz])))
        if 'mesh' in data:
            color = {'link1': '.9 .6 .2 1', 'link2': '.2 .55 .8 1'}.get(name, '.2 .2 .22 1')
            ET.SubElement(bodies[name], 'geom', name=name+'_geom', type='mesh', mesh=name, rgba=color)
    contacts = ET.SubElement(root, 'contact')
    for a, b in manifest['collision_exclusions']:
        ET.SubElement(contacts, 'exclude', body1=a, body2=b)
    actuator = ET.SubElement(root, 'actuator')
    for name in JOINT_MAP.values():
        force = manifest['controller']['max_force_n']
        ET.SubElement(actuator, 'position', joint=name, name=name, kp=str(manifest['controller']['kp_n_per_m']),
                      kv=str(manifest['controller']['kd_n_s_per_m']), forcerange=f'{-force} {force}')
    output.mkdir(parents=True, exist_ok=True)
    xml = ET.tostring(root, encoding='unicode')
    (output / 'pinch.xml').write_text(xml)
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # Compare MuJoCo body frames against the exported manifest at all three states.
    frame_error = 0.
    for alpha in (0., .5, 1.):
        cfg = {name: alpha*manifest['grip']['closed'][name] for name in JOINT_MAP.values()}
        for name, value in cfg.items():
            data.qpos[model.joint(name).qposadr[0]] = value
        mujoco.mj_forward(model, data)
        for link, pose in link_transforms(manifest, cfg).items():
            expected = W_G @ T_GRASP_BASE @ pose
            index = model.body(link).id
            frame_error = max(frame_error, float(np.abs(data.xpos[index]-expected[:3, 3]).max()),
                              float(np.abs(data.xmat[index].reshape(3, 3)-expected[:3, :3]).max()))
    if frame_error > 1e-8:
        raise AssertionError(f'MuJoCo FK mismatch: {frame_error}')
    mujoco.mj_resetData(model, data)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, .10]; camera.distance = .55; camera.azimuth = 135; camera.elevation = -15
    renderer = mujoco.Renderer(model, height=480, width=640) if render else None
    trace, frames = [], []
    forbidden = set(); held_contact_steps = 0; hold_steps = 0
    for step in range(6000):
        t = step*.001
        alpha = min(t/1.5, 1.)
        for name in JOINT_MAP.values():
            data.ctrl[model.actuator(name).id] = alpha*manifest['grip']['closed'][name]
        lift = .12*np.clip((t-2.5)/2., 0., 1.)
        data.mocap_pos[0, 2] = W_A[2, 3] + lift
        mujoco.mj_step(model, data)
        pairs = set()
        for contact in data.contact:
            a = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom1)
            b = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, contact.geom2)
            pair = frozenset((a, b))
            if 'object_geom' in pair:
                pairs.update(pair-{'object_geom'})
            if pair & {'base_link_geom', 'adapter_geom'} and pair & {'object_geom', 'table'}:
                forbidden.add(tuple(sorted(pair)))
            if 'table' in pair and pair & {'link1_geom', 'link2_geom'}:
                forbidden.add(tuple(sorted(pair)))
        if t > 5.5:
            hold_steps += 1
            held_contact_steps += int({'link1_geom', 'link2_geom'} <= pairs)
        if step % 50 == 0:
            trace.append({'time_s': t, 'object_z_m': float(data.xpos[model.body('object').id, 2]), 'lift_m': float(lift)})
            if renderer:
                renderer.update_scene(data, camera)
                frames.append(renderer.render().copy())
    final_z = float(data.xpos[model.body('object').id, 2])
    retained = hold_steps > 0 and held_contact_steps == hold_steps
    result = {'simulator': 'MuJoCo '+mujoco.__version__, 'object': '35 x 20 x 25 mm box, mass 30 g',
              'friction': .8, 'controller': manifest['controller'], 'lift_command_m': .12,
              'object_final_height_m': final_z, 'object_lift_m': final_z-.013, 'two_finger_contact_at_hold': retained,
              'forbidden_contacts': sorted(forbidden), 'frame_max_error': frame_error,
              'passed': bool(final_z > .1 and retained and not forbidden),
              'scope': 'Prescribed centered pinch, convex mesh collisions; not a learned-grasp benchmark or robot-arm execution'}
    (output/'simulation.json').write_text(json.dumps(result, indent=4)+'\n')
    (output/'trace.json').write_text(json.dumps(trace, indent=4)+'\n')
    if renderer:
        from PIL import Image
        images = [Image.fromarray(frame) for frame in frames]
        images[0].save(output/'pinch.gif', save_all=True, append_images=images[1:], duration=50, loop=0)
        Image.fromarray(frames[-1]).save(output/'hold.png')
        renderer.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--bundle', type=Path)
    parser.add_argument('--skip-inference', action='store_true')
    parser.add_argument('--render', action='store_true')
    args = parser.parse_args()
    paths = load_paths(args.config)
    bundle = (args.bundle or paths.data_dir/'grippers/generated/gloria_m').resolve()
    output = paths.data_dir/'validation/gloria_m'
    metadata = json.loads((bundle/'registration.json').read_text())
    for name, digest in metadata['artifacts'].items():
        if sha256(bundle/name) != digest:
            raise ValueError(f'Generated artifact changed: {name}')
    manifest = json.loads((bundle/'manifest.json').read_text())
    result = {'fingerprint': metadata['fingerprint'], 'urdf_frame_max_error': check_frames(bundle, manifest)}
    result['geometry'] = check_geometry(bundle)
    result['simulation'] = simulate(bundle, output, args.render)
    if not args.skip_inference:
        os.environ['GRASPGENX_CHECKPOINT_DIR'] = str(paths.data_dir/'checkpoints/graspgenx')
        os.environ['GRASPGENX_GRIPPER_CFG_DIR'] = str(paths.data_dir/'grippers/gripper_descriptions')
        import torch
        from graspgenx.grasp_server import GraspGenXSampler, load_grasp_gen_model
        from graspgenx.utils.checkpoint_io import load_model_cfg
        from graspgenx.x_grippers import resolve_gripper_info, resolve_gripper_asset_dir
        if Path(resolve_gripper_asset_dir('gloria_m')).resolve() != bundle:
            raise AssertionError('Native Gloria lookup resolved the wrong bundle')
        assert resolve_gripper_info('franka_panda').gripper_name == 'franka_panda'
        cfg = load_model_cfg(str(paths.data_dir/'checkpoints/graspgenx/release/gen'), str(paths.data_dir/'checkpoints/graspgenx/release/dis'))
        if cfg.diffusion.gripper_backbone != 'sweep_volume_v2' or cfg.discriminator.gripper_backbone != 'sweep_volume_v2':
            raise ValueError('Only the validated sweep_volume_v2 conditioning is supported')
        model = load_grasp_gen_model(cfg)
        sampler = GraspGenXSampler(cfg, gripper_name='gloria_m', model=model)
        mesh = trimesh.creation.box(extents=[.035, .020, .025])
        points, _ = trimesh.sample.sample_surface(mesh, 2048, seed=42)
        torch.manual_seed(42); np.random.seed(42)
        grasps, scores = sampler.run_inference(np.asarray(points, dtype=np.float32), sampler, num_grasps=64, topk_num_grasps=16,
                                              min_grasps=1, max_tries=1, remove_outliers=False)
        if len(grasps) == 0 or not torch.isfinite(grasps).all() or not torch.isfinite(scores).all():
            raise AssertionError('No finite Gloria grasp results')
        np.savez(output/'inference.npz', points=points, grasps=grasps.cpu().numpy(), scores=scores.cpu().numpy())
        result['inference'] = {'gripper_id': 'gloria_m', 'returned_grasps': len(grasps), 'standard_lookup_preserved': True,
                               'collision_status': 'unchecked', 'quality': 'not evaluated', 'gpu': torch.cuda.get_device_name()}
    else:
        result['inference'] = {'status': 'not_run'}
    (output/'validation.json').write_text(json.dumps(result, indent=4)+'\n')
    print(json.dumps(result, indent=4))
    if not result['simulation']['passed']:
        raise SystemExit('Representative simulated grasp failed; see simulation.json')


if __name__ == '__main__':
    main()
