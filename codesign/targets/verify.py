"""Independent physics checks with a floating, actuated Piper gripper.

No arm IK is involved. The gripper is moved by mocap, fingers close under force,
and objects/articulations respond only through simulated contact. Failed checks
remain failed; annotation coverage is never reported as execution success.
"""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from byorobotsim.embodiment_data import embodiment_root
from byorobotsim.sim import SimulationConfig
from codesign.tools import DesignTools
from codesign.tools.scene import matrix, entity_body, region_pose
from codesign.tools.target_resolution import resolve_target, state_joint


class QuietViewer:
    def scene(self, *args): pass
    def camera(self, *args): pass


def build_probe(owner, baseline, directory, *, configure_spec=None):
    """Build an isolated hand probe, optionally adapting its scene before compilation."""
    path = directory / 'scene.xml'
    mujoco.mj_saveLastXML(str(path), owner.model)
    spec = mujoco.MjSpec.from_file(str(path))
    hand = mujoco.MjSpec.from_file(str(embodiment_root() / 'grippers/piper_hand/gripper.urdf'))
    hand.compiler.fusestatic = False
    spec.worldbody.add_body(name='probe_driver', mocap=True, pos=[0, 0, 4])
    root = spec.worldbody.add_body(name='probe', pos=[0, 0, 4])
    root.add_freejoint(name='probe_free')
    spec.attach(hand, prefix='probe/', frame=root.add_frame())
    spec.add_equality(type=mujoco.mjtEq.mjEQ_WELD, name1='probe_driver', name2='probe',
                      objtype=mujoco.mjtObj.mjOBJ_BODY, solref=[.002, 1], solimp=[.9999, .9999, .001, .5, 2],
                      data=[0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1])
    for name in ('joint7', 'joint8'):
        actuator = spec.add_actuator(name='probe/' + name, target='probe/' + name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        actuator.set_to_position(kp=400)
        actuator.forcelimited = True
        actuator.forcerange = [-10, 10]
    if configure_spec is not None:
        configure_spec(spec)
    model = spec.compile()
    # Scene previews omit runtime contact settings. Match the task runtime so
    # preview defaults do not introduce artificial slip in physical probes.
    config = SimulationConfig()
    model.opt.cone = (mujoco.mjtCone.mjCONE_ELLIPTIC if config.mujoco_cone == 'elliptic'
                      else mujoco.mjtCone.mjCONE_PYRAMIDAL)
    model.opt.impratio = config.mujoco_impratio
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    for name in ('joint7', 'joint8'):
        joint = model.joint('probe/' + name).id
        model.dof_damping[model.jnt_dofadr[joint]] = 1.
        model.jnt_solref[joint] = [.002, 1.]
    data = mujoco.MjData(model)
    # Match joints by name rather than assuming identical qpos ordering.
    for j in range(owner.model.njnt):
        new = model.joint(owner.model.joint(j).name).id
        n = 7 if owner.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
        a, b = owner.model.jnt_qposadr[j], model.jnt_qposadr[new]
        data.qpos[b:b+n] = baseline.qpos[a:a+n]
    for name in ('joint7', 'joint8'):
        data.qpos[model.joint('probe/' + name).qposadr[0]] = .035
        data.ctrl[model.actuator('probe/' + name).id] = .035
    mujoco.mj_forward(model, data)
    return model, data


def move(model, data, start, end, seconds, opening, *, contact_body=None, evidence=None):
    p0, q0 = np.array(start['position_m']), np.array(start['quaternion_wxyz'])
    p1, q1 = np.array(end['position_m']), np.array(end['quaternion_wxyz'])
    rotations = Rotation.from_quat(np.array([q0, q1])[:, [1, 2, 3, 0]])
    interpolation = Slerp([0, 1], rotations)
    steps = max(1, int(seconds / model.opt.timestep))
    if data.time == 0:
        address = model.joint('probe_free').qposadr[0]
        data.qpos[address:address + 3] = p0 - matrix(q0) @ [0, 0, .13]
        data.qpos[address + 3:address + 7] = q0
    for i in range(steps):
        alpha = (i + 1) / steps
        alpha = alpha * alpha * (3 - 2 * alpha)
        q = interpolation(alpha).as_quat()[[3, 0, 1, 2]]
        p = p0 * (1 - alpha) + p1 * alpha
        data.mocap_pos[0] = p - matrix(q) @ [0, 0, .13]
        data.mocap_quat[0] = q
        for name in ('joint7', 'joint8'):
            data.ctrl[model.actuator('probe/' + name).id] = opening / 2
        mujoco.mj_step(model, data)
        if contact_body is not None and evidence is not None:
            evidence['contact_steps'] = evidence.get('contact_steps', 0) + int(any(
                contact_body in model.geom_bodyid[c.geom] and any((model.body(model.geom_bodyid[g]).name or '').startswith('probe/') for g in c.geom) for c in data.contact))
    return end


def check(owner, directory, target_id=None):
    rows = []
    targets = owner.targets['targets']
    for target in targets:
        if target_id is not None and target['id'] != target_id:
            continue
        if target['kind'] not in ('grasp', 'articulation'):
            continue
        if target['kind'] == 'articulation' and any(r['kind'] == 'articulation' and r.get('frame') == target['frame'] for r in rows):
            continue
        baseline, resolved = resolve_target(owner, target['id'])
        # Endpoint transfers assume source and destination access fixtures open.
        # Opening/closing interactions are checked independently below.
        if target['kind'] == 'grasp':
            placement = next(t for t in targets if t['kind'] == 'place' and t['frame'] == target['frame'])
            for state in placement.get('scene_state', []):
                joint = state_joint(owner, state)
                baseline.qpos[owner.model.jnt_qposadr[joint]] = np.interp(state['fraction'], [0, 1], owner.model.jnt_range[joint])
            mujoco.mj_forward(owner.model, baseline)
        model, data = build_probe(owner, baseline, directory)
        pose = resolved['pose_world']
        approach = dict(pose, position_m=(np.array(pose['position_m']) - matrix(pose['quaternion_wxyz']) @ [0, 0, .12]).tolist())
        move(model, data, approach, approach, .1, .07)
        move(model, data, approach, pose, 1., .07)
        move(model, data, pose, pose, 1., 0.)
        frame = target['frame']
        probe_owner = SimpleNamespace(model=model, workspace=owner.workspace)
        body = entity_body(probe_owner, frame['entity_id'], frame.get('link_id'))
        contacts = [c for c in data.contact if body in model.geom_bodyid[c.geom] and any((model.body(model.geom_bodyid[g]).name or '').startswith('probe/') for g in c.geom)]
        row = dict(target_id=target['id'], kind=target['kind'], entity_id=frame['entity_id'], frame=frame, grasp_contacts=len(contacts))
        if target['kind'] == 'grasp':
            before = data.xpos[body].copy()
            lifted = dict(pose, position_m=(np.array(pose['position_m']) + [0, 0, .12]).tolist())
            move(model, data, pose, lifted, 1.5, 0.)
            move(model, data, lifted, lifted, .5, 0.)
            lift = float(data.xpos[body, 2] - before[2])
            row.update(lift_m=lift, lift_passed=bool(contacts and lift > .08), test='contact_lift_transfer_release')
            placement = next(t for t in targets if t['kind'] == 'place' and t['frame'] == frame)
            _, destination = resolve_target(owner, placement['id'])
            end = destination['pose_world']
            height = max(lifted['position_m'][2], end['position_m'][2]) + .3
            above_start = dict(lifted, position_m=[*lifted['position_m'][:2], height])
            above_end = dict(end, position_m=[*end['position_m'][:2], height])
            move(model, data, lifted, above_start, 1.5, 0.)
            row['after_lift_position_m'] = data.xpos[body].tolist()
            move(model, data, above_start, above_end, 2.5, 0.)
            row['after_transfer_position_m'] = data.xpos[body].tolist()
            move(model, data, above_end, end, 2., 0.)
            move(model, data, end, end, .5, .07)
            move(model, data, end, above_end, 1., .07)
            move(model, data, above_end, above_end, 1., .07)
            rp, rq = region_pose(probe_owner, data, placement['object_state']['region_id'])
            region = owner.workspace.regions[placement['object_state']['region_id']]
            from itertools import product
            corners = np.array(list(product(*zip(*target['collision_bounds_m']))))
            world = corners @ data.xmat[body].reshape(3, 3).T + data.xpos[body]
            local = (world - rp) @ matrix(rq)
            contained = bool(np.all(np.abs(local[:, :2]) <= np.array(region.size_m) / 2 + .005))
            support = entity_body(probe_owner, region.frame.entity_id, region.frame.link_id)
            supported = any(set(model.geom_bodyid[c.geom]) == {body, support} for c in data.contact)
            released = not any(body in model.geom_bodyid[c.geom] and any((model.body(model.geom_bodyid[g]).name or '').startswith('probe/') for g in c.geom) for c in data.contact)
            velocity = np.empty(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 0)
            stable = np.linalg.norm(velocity[:3]) < .1 and np.linalg.norm(velocity[3:]) < .02
            if placement['object_state']['region_id'] == 'trash_bin_interior':
                contained = contained and local[:, 2].min() >= -.005 and local[:, 2].max() <= .34
            if owner.task_document['workspace_type'] != 'workstation_desk':
                # A rack body spans several shelves: contact alone cannot identify
                # the correct level. Match the storage task's footprint and height.
                contained = bool(np.all(np.abs(local[:, :2]) <= np.array(region.size_m) / 2 + 1e-6)
                                 and local[:, 2].min() >= -.005)
                supported = supported and abs(local[:, 2].min()) <= .005
                if region.id.startswith('container_'):
                    contained = contained and local[:, 2].max() <= .057
            if region.id == 'rod_target':
                hook = matrix(rq).T @ (data.xpos[body] + data.xmat[body].reshape(3, 3) @ [0, 0, .18] - rp)
                contained = abs(hook[0]) < .34 and abs(hook[1]) < .012 and abs(hook[2] + .004) < .018
                supported = any(set(model.geom_bodyid[c.geom]) == {body, support} for c in data.contact)
                contained = contained and data.xmat[body].reshape(3, 3)[2, 2] > .95
            if getattr(owner.task_cls, 'MODE', '') == 'stack':
                # Isolated transfers cannot certify a multi-object contact stack.
                row['limitation'] = 'Ordered stack execution requires a sequential multi-object probe'
                supported = False
            row.update(final_position_m=data.xpos[body].tolist(), goal_origin_m=rp.tolist(),
                       final_goal_bounds_m=[local.min(0).tolist(), local.max(0).tolist()],
                       placement_target=placement['id'], contained=bool(contained), supported=bool(supported),
                       released=bool(released), settled=bool(stable),
                       passed=bool(row['lift_passed'] and contained and supported and released and stable))
        else:
            end_target = next(t for t in targets if t['kind'] == 'articulation' and t['frame'] == frame and t['id'] != target['id'])
            _, endpoint = resolve_target(owner, end_target['id'])
            joint = state_joint(SimpleNamespace(model=model), target['scene_state'][0])
            address = model.jnt_qposadr[joint]
            low, high = model.jnt_range[joint]
            evidence = {}
            follow_articulation(owner, target, end_target, model, data, body, evidence)
            achieved = float(data.qpos[address])
            desired = np.interp(end_target['scene_state'][0]['fraction'], [0, 1], [low, high])
            forward = abs(achieved - desired) < .1 * (high - low)
            follow_articulation(owner, end_target, target, model, data, body, evidence)
            reverse = float(data.qpos[address])
            original = np.interp(target['scene_state'][0]['fraction'], [0, 1], [low, high])
            row.update(test='contact_joint_arc_and_return', forward_position=achieved, return_position=reverse,
                       contact_steps=evidence.get('contact_steps', 0),
                       passed=bool(evidence.get('contact_steps') and forward and abs(reverse - original) < .1 * (high - low)))
        rows.append(row)
    return dict(task=owner.args.task, layout=owner.args.layout, style=owner.args.style,
                method='Floating Piper with force-limited fingers; no object teleportation during interaction',
                checks=rows, passed=bool(rows) and all(r['passed'] for r in rows),
                limitations=['Arm motion not tested', 'Benchmark success predicate and 0.3s stability window not certified', 'Transfers condition on open access fixtures; full task sequence not certified'])


def follow_articulation(owner, start, end, model, data, body, evidence):
    """Follow the joint arc instead of the chord between hinge endpoints."""
    previous = resolve_target(owner, start['id'])[1]['pose_world']
    for alpha in np.linspace(0, 1, 41)[1:]:
        target = deepcopy(start)
        target['scene_state'][0]['fraction'] = ((1 - alpha) * start['scene_state'][0]['fraction']
                                               + alpha * end['scene_state'][0]['fraction'])
        proxy = SimpleNamespace(**vars(owner))
        proxy.targets = dict(targets=[target])
        current = resolve_target(proxy, target['id'])[1]['pose_world']
        move(model, data, previous, current, .05, 0., contact_body=body, evidence=evidence)
        previous = current


def main():
    from codesign.targets.validate import SUITES
    from codesign.targets import catalog_path
    from byorobotsim.envs.task.registry import TASK_REGISTRY
    import hashlib
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', default='workstation_assistant', choices=(*SUITES, 'all'))
    parser.add_argument('--task', default='all')
    parser.add_argument('--layout', default='layout01')
    parser.add_argument('--style', default='style01')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    os.environ.setdefault('MUJOCO_GL', 'egl')
    reports = []
    for suite in SUITES if args.suite == 'all' else (args.suite,):
        tasks = [c.TASK_ID for c in TASK_REGISTRY[suite]] if args.task == 'all' else [args.task]
        for task in tasks:
            with tempfile.TemporaryDirectory() as temp:
                config = SimpleNamespace(output=Path(temp), suite=suite, task=task,
                    layout=args.layout, style=args.style, seed=0, image_size=128, max_robots=4, max_modules=120)
                owner = None
                try:
                    owner = DesignTools(config, QuietViewer())
                    rows, seen = [], set()
                    for target in owner.targets['targets']:
                        if target['kind'] == 'place':
                            continue  # checked by the matching grasp's transfer/release
                        key = json.dumps(target['frame'], sort_keys=True)
                        if target['kind'] == 'articulation' and key in seen:
                            continue  # both endpoints checked by forward/return
                        seen.add(key)
                        try:
                            report = check(owner, Path(temp), target['id'])
                            for row in report['checks']:
                                row['covered_target_ids'] = [t['id'] for t in owner.targets['targets'] if t['frame'] == target['frame']]
                            rows.extend(report['checks'])
                        except Exception as exc:
                            rows.append(dict(target_id=target['id'], covered_target_ids=[t['id'] for t in owner.targets['targets'] if t['frame'] == target['frame']], passed=False, error=f'{type(exc).__name__}: {exc}'))
                    report = dict(task=task, suite=suite, layout=args.layout, style=args.style,
                        checks=rows, passed=bool(rows) and all(r['passed'] for r in rows),
                        catalog_sha256=hashlib.sha256(catalog_path(task, suite).read_bytes()).hexdigest())
                except Exception as exc:
                    report = dict(task=task, suite=suite, passed=False, error=f'{type(exc).__name__}: {exc}')
                finally:
                    if owner is not None:
                        owner.close()
                reports.append(report)
                print(f"{suite}/{task}: {'passed' if report['passed'] else 'failed'}", flush=True)
                result = dict(method='Floating Piper, force-limited contact lift/transfer/release and joint-arc forward/return',
                    limitations=['No arm IK', 'Transfers condition on open access fixtures',
                                 'Full benchmark task sequence, controls, stack and stability window not certified'],
                    passed=all(r['passed'] for r in reports), reports=reports)
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(json.dumps(result, indent=2) + '\n')
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
