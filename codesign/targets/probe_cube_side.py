"""Test centered side grasps of temporary cube sizes without editing scene assets.

The floating Piper probe checks hand/fixture collisions and object slip relative
to the actual hand, not just the commanded mocap pose. It does not certify arm IK.
"""
from __future__ import annotations

import argparse
import json
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from codesign.tools import DesignTools
from codesign.tools.scene import entity_body, matrix, region_pose
from codesign.tools.target_resolution import resolve_target
from codesign.targets.verify import QuietViewer, build_probe

TASKS = ('put_red_cube_from_shelf1_to_desk', 'put_orange_cube_from_shelf2_to_drawer3',
         'put_pink_cube_from_shelf3_to_desk')
SIDE_ROTATION = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])


def trial(task: str, size: float, yaw: float, layout: str, style: str) -> dict:
    """Close, lift 3 cm, withdraw 25 cm, and hold a temporary cube for two seconds."""
    with TemporaryDirectory() as temp:
        directory = Path(temp)
        owner = DesignTools(SimpleNamespace(output=directory, suite='workstation_assistant', task=task,
            layout=layout, style=style, seed=0, image_size=96, max_robots=4, max_modules=120), QuietViewer())
        try:
            target = next(t for t in owner.targets['targets'] if t['kind'] == 'grasp')
            baseline, _ = resolve_target(owner, target['id'])
            source_body = entity_body(owner, target['frame']['entity_id'])
            body_name = owner.model.body(source_body).name
            raw = owner.task_document['scenario']['objects'][0]
            support_position, support_quaternion = region_pose(owner, baseline, raw['placement']['region'])
            support_rotation = matrix(support_quaternion)
            cube_rotation = support_rotation @ Rotation.from_euler('z', yaw, degrees=True).as_matrix()
            center = baseline.xpos[source_body].copy()
            center[2] = support_position[2] + size / 2
            asset = owner.workspace.all_objects[target['frame']['entity_id']].source
            dimensions = np.asarray(json.loads((asset.mujoco_path.parent / 'asset.json').read_text())['dimensions_m']) * asset.scale
            if not np.allclose(dimensions, dimensions[0]):
                raise ValueError('Side-grasp size trials require an authored cube')

            def resize_cube(spec):
                """Scale only the temporary cube mesh and inertia, keeping mass and friction."""
                cube = spec.body(body_name)
                cube.ipos = [0, 0, 0]
                cube.iquat = [1, 0, 0, 0]
                cube.inertia = [cube.mass * size ** 2 / 6] * 3
                for geom in cube.geoms:
                    mesh = spec.mesh(geom.meshname)
                    mesh.scale = np.asarray(mesh.scale) * size / dimensions[0]

            model, data = build_probe(owner, baseline, directory, configure_spec=resize_cube)
            body = model.body(body_name).id
            joint = model.body_jntadr[body]
            address = model.jnt_qposadr[joint]
            data.qpos[address:address + 7] = np.r_[center, Rotation.from_matrix(cube_rotation).as_quat(scalar_first=True)]
            mujoco.mj_forward(model, data)
            rotation = cube_rotation @ SIDE_ROTATION
            quaternion = Rotation.from_matrix(rotation).as_quat(scalar_first=True)
            hand_bodies = {i for i in range(model.nbody) if (model.body(i).name or '').startswith('probe/')}
            hand_root = model.body('probe').id
            hand_geoms = [i for i in range(model.ngeom) if model.geom_bodyid[i] in hand_bodies and (model.geom_contype[i] or model.geom_conaffinity[i])]
            fixtures = [i for i in range(model.ngeom) if model.geom_bodyid[i] not in hand_bodies | {body} and (model.geom_contype[i] or model.geom_conaffinity[i])]
            hand_address = model.joint('probe_free').qposadr[0]
            minimum_clearance = .1
            for distance in np.linspace(.25, 0, 51):
                tcp = center - rotation[:, 2] * distance
                data.qpos[hand_address:hand_address + 7] = np.r_[tcp - rotation @ [0, 0, .13], quaternion]
                for name in ('joint7', 'joint8'):
                    data.qpos[model.joint('probe/' + name).qposadr[0]] = .035
                mujoco.mj_forward(model, data)
                for a in hand_geoms:
                    for b in fixtures:
                        minimum_clearance = min(minimum_clearance, float(mujoco.mj_geomDistance(model, data, a, b, .1, None)))
            approach = center - rotation[:, 2] * .25
            data.qpos[hand_address:hand_address + 7] = np.r_[approach - rotation @ [0, 0, .13], quaternion]
            data.qvel[:] = 0
            mujoco.mj_forward(model, data)
            collision_samples = 0
            worst_penetration = 0.
            max_slip = 0.
            max_rotation = 0.
            reference = None

            def relative_pose():
                """Measure cube pose relative to the actual floating gripper."""
                hand_rotation = data.xmat[hand_root].reshape(3, 3)
                return (hand_rotation.T @ (data.xpos[body] - data.xpos[hand_root]),
                        hand_rotation.T @ data.xmat[body].reshape(3, 3))

            def move(start, end, seconds, opening):
                """Move at fixed orientation while monitoring every physics step."""
                nonlocal collision_samples, worst_penetration, max_slip, max_rotation
                for i in range(max(1, round(seconds / model.opt.timestep))):
                    alpha = (i + 1) / max(1, round(seconds / model.opt.timestep))
                    alpha = alpha * alpha * (3 - 2 * alpha)
                    tcp = start * (1 - alpha) + end * alpha
                    data.mocap_pos[0] = tcp - rotation @ [0, 0, .13]
                    data.mocap_quat[0] = quaternion
                    for name in ('joint7', 'joint8'):
                        data.ctrl[model.actuator('probe/' + name).id] = opening / 2
                    mujoco.mj_step(model, data)
                    for contact in data.contact:
                        a, b = model.geom_bodyid[contact.geom]
                        if ((a in hand_bodies and b not in hand_bodies | {body}) or
                            (b in hand_bodies and a not in hand_bodies | {body})) and contact.dist < -1e-5:
                            collision_samples += 1
                            worst_penetration = min(worst_penetration, float(contact.dist))
                    if reference is not None:
                        position, orientation = relative_pose()
                        max_slip = max(max_slip, float(np.linalg.norm(position - reference[0])))
                        max_rotation = max(max_rotation, float(Rotation.from_matrix(orientation @ reference[1].T).magnitude()))

            move(approach, approach, .2, .07)
            move(approach, center, 1.5, .07)
            move(center, center, 1., 0.)
            reference = relative_pose()
            lifted = center + [0, 0, .03]
            retreat = lifted - rotation[:, 2] * .25
            move(center, lifted, 1., 0.)
            move(lifted, retreat, 1.5, 0.)
            move(retreat, retreat, 2., 0.)
            contacts = {model.body(b).name for c in data.contact for b in model.geom_bodyid[c.geom]
                        if body in model.geom_bodyid[c.geom] and b in hand_bodies}
            velocity = np.empty(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 0)
            displacement = data.xpos[body] - center
            passed = (minimum_clearance >= .002 and not collision_samples and len(contacts) >= 2
                      and max_slip <= .005 and max_rotation <= np.deg2rad(10)
                      and np.linalg.norm(velocity[3:]) < .02 and np.linalg.norm(velocity[:3]) < .1
                      and np.dot(displacement, -rotation[:, 2]) > .23)
            return dict(task=task, layout=layout, style=style, cube_size_m=size, yaw_deg=yaw,
                geometry='scaled_asset_mesh',
                timestep_sec=float(model.opt.timestep), friction_cone='elliptic' if model.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC else 'pyramidal',
                friction_impratio=float(model.opt.impratio),
                mass_kg=float(model.body_mass[body]), minimum_clearance_m=minimum_clearance,
                fixture_collision_samples=collision_samples, worst_penetration_m=worst_penetration,
                max_relative_slip_m=max_slip, max_relative_rotation_deg=float(np.rad2deg(max_rotation)),
                final_contact_links=sorted(contacts), final_linear_speed_m_s=float(np.linalg.norm(velocity[3:])),
                final_angular_speed_rad_s=float(np.linalg.norm(velocity[:3])), displacement_m=displacement.tolist(), passed=bool(passed))
        finally:
            owner.close()


def main():
    """Save every trial, including failures, for the requested sizes and yaws."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sizes', type=float, nargs='+', default=[.060, .064, .066])
    parser.add_argument('--yaws', type=float, nargs='+', default=[0])
    parser.add_argument('--tasks', nargs='+', default=TASKS)
    parser.add_argument('--layout', default='layout01')
    parser.add_argument('--style', default='style01')
    parser.add_argument('--all-variants', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for size in args.sizes:
        if not 0 < size < .07:
            parser.error('Cube size must be positive and below Piper jaw travel (0.07 m)')
        for yaw in args.yaws:
            variants = [(f'layout{layout:02}', f'style{style:02}') for layout, style in product(range(1, 5), repeat=2)] if args.all_variants else [(args.layout, args.style)]
            for task, (layout, style) in product(args.tasks, variants):
                row = trial(task, size, yaw, layout, style)
                rows.append(row)
                print(json.dumps(row), flush=True)
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(json.dumps(dict(method='Centered side grasp, 3 cm lift, 25 cm withdrawal, 2 s hold; isolated resized cubes with original masses',
                    limits=dict(minimum_clearance_m=.002, max_relative_slip_m=.005, max_relative_rotation_deg=10),
                    limitations=['Floating gripper only; no arm IK', 'No full task transfer/release'], trials=rows), indent=2) + '\n')
    raise SystemExit(0 if all(row['passed'] for row in rows) else 1)


if __name__ == '__main__':
    main()
