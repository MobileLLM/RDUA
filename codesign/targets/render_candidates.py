"""Screen floating Piper endpoints and render three alternatives in three views.

Run with uv run python -m codesign.targets.render_candidates --output PATH.
This is static geometry screening, not arm IK or grasp execution.
"""
import argparse
import hashlib
import json
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import mujoco
import numpy as np
from PIL import Image, ImageDraw
from byorobotsim.embodiment_data import embodiment_root
from byorobotsim.sim.engines.base.naming import scene_camera
from byorobotsim.envs.task.registry import TASK_REGISTRY
from codesign.targets import candidate_poses, catalog_path
from codesign.targets.validate import check_geometry
from codesign.targets.verify import QuietViewer
from codesign.tools import DesignTools
from codesign.tools.scene import matrix
from codesign.tools.target_resolution import resolve_target

COLORS = [(0.1, .75, 1, .72), (1, .5, .08, .72), (.8, .2, .85, .72)]


def build_hands(owner, baseline, resolved, directory):
    path = directory / 'scene.xml'
    mujoco.mj_saveLastXML(str(path), owner.model)
    spec = mujoco.MjSpec.from_file(str(path))
    for i, target in enumerate(resolved):
        pose = target['pose_world']
        p, q = np.array(pose['position_m']), np.array(pose['quaternion_wxyz'])
        root = spec.worldbody.add_body(name=f'candidate{i}', pos=p - matrix(q) @ [0, 0, .13], quat=q)
        root.add_freejoint(name=f'candidate{i}_free')
        hand = mujoco.MjSpec.from_file(str(embodiment_root() / 'grippers/piper_hand/gripper.urdf'))
        hand.compiler.fusestatic = False
        spec.attach(hand, prefix=f'candidate{i}/', frame=root.add_frame())
    model = spec.compile()
    model.vis.global_.offwidth = 1800
    model.vis.global_.offheight = 900
    data = mujoco.MjData(model)
    for j in range(owner.model.njnt):
        new = model.joint(owner.model.joint(j).name).id
        n = 7 if owner.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
        a, b = owner.model.jnt_qposadr[j], model.jnt_qposadr[new]
        data.qpos[b:b+n] = baseline.qpos[a:a+n]
    groups = []
    for i, target in enumerate(resolved):
        for joint in ('joint7', 'joint8'):
            data.qpos[model.joint(f'candidate{i}/{joint}').qposadr[0]] = min(.07, target['requested_opening_m']) / 2
        geoms = [g for g in range(model.ngeom) if (model.body(model.geom_bodyid[g]).name or '').startswith(f'candidate{i}/')]
        for g in geoms:
            model.geom_rgba[g] = COLORS[i % len(COLORS)]
            model.geom_matid[g] = -1
        groups.append(geoms)
    mujoco.mj_forward(model, data)
    return model, data, groups


def screen(model, data, groups, resolved):
    """Each alternative is checked alone; ghost-to-ghost overlap is irrelevant."""
    rows = []
    types, affinities = model.geom_contype.copy(), model.geom_conaffinity.copy()
    try:
        for i, target in enumerate(resolved):
            model.geom_contype[:] = types
            model.geom_conaffinity[:] = affinities
            for j, geoms in enumerate(groups):
                if j != i:
                    model.geom_contype[geoms] = 0
                    model.geom_conaffinity[geoms] = 0
            mujoco.mj_forward(model, data)
            collisions = []
            for contact in data.contact:
                a, b = map(int, contact.geom)
                if (a in groups[i] or b in groups[i]) and contact.dist < -.001:
                    collisions.append(dict(bodies=[model.body(model.geom_bodyid[g]).name for g in (a,b)], penetration_m=float(-contact.dist)))
            compatible = target['compatibility'] == 'within_nominal_opening'
            rows.append(dict(candidate_index=i, pose_world=target['pose_world'],
                requested_opening_m=target['requested_opening_m'], displayed_opening_m=min(.07, target['requested_opening_m']),
                opening_compatible=compatible, collisions=collisions,
                passed=compatible and not collisions))
    finally:
        model.geom_contype[:] = types
        model.geom_conaffinity[:] = affinities
        mujoco.mj_forward(model, data)
    return rows


def render(model, data, resolved, path, title, size):
    frames = []
    option = mujoco.MjvOption()
    option.geomgroup[3:] = 0
    with mujoco.Renderer(model, height=size, width=size) as renderer:
        for camera in [scene_camera(f'camera_{i}') for i in (1, 2, 3)]:
            renderer.update_scene(data, camera=camera, scene_option=option)
            frames.append(renderer.render().copy())
    strip = Image.fromarray(np.concatenate(frames, axis=1))
    image = Image.new('RGB', (size*3, size+64), '#17202b')
    image.paste(strip, (0, 64))
    draw = ImageDraw.Draw(image)
    draw.text((12, 8), title, fill='white')
    draw.text((12, 29), 'C1 cyan | C2 orange | C3 purple -- simultaneous alternatives, not simultaneous execution', fill='white')
    for i, label in enumerate(['Scene camera 1', 'Scene camera 2', 'Scene camera 3']):
        draw.text((i*size+12, 48), label, fill='white')
    image.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--task', default='all')
    parser.add_argument('--layout', default='layout01')
    parser.add_argument('--style', default='style01')
    parser.add_argument('--size', type=int, default=640)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    for cls in TASK_REGISTRY['workstation_assistant']:
        if args.task not in ('all', cls.TASK_ID):
            continue
        with TemporaryDirectory() as temp:
            config = SimpleNamespace(output=Path(temp), suite='workstation_assistant', task=cls.TASK_ID,
                layout=args.layout, style=args.style, seed=0, image_size=96, max_robots=4, max_modules=120)
            owner = DesignTools(config, QuietViewer())
            try:
                geometry = check_geometry(owner)
                for target in owner.targets['targets']:
                    states = [resolve_target(owner, target['id'], i) for i in range(len(candidate_poses(target)))]
                    resolved = [t for _, t in states]
                    model, data, groups = build_hands(owner, states[0][0], resolved, Path(temp))
                    rows = screen(model, data, groups, resolved)
                    name = f"{cls.TASK_ID}__{target['id']}.png"
                    render(model, data, resolved, args.output/name, f"{cls.TASK_ID} / {target['id']}", args.size)
                    reports.append(dict(task=cls.TASK_ID, target_id=target['id'], image=name,
                        catalog_sha256=hashlib.sha256(catalog_path(cls.TASK_ID).read_bytes()).hexdigest(),
                        geometry_passed=all(r['passed'] for r in geometry['checks'] if r['target_id']==target['id']),
                        passed=any(r['passed'] for r in rows), candidates=rows))
                    print(f"{target['id']}: {sum(r['passed'] for r in rows)}/{len(rows)} clear compatible endpoints", flush=True)
            finally:
                owner.close()
    if not reports:
        parser.error('No matching task')
    result = dict(method='Independent static floating Piper endpoint collision screening; any candidate may pass',
        limitations=['No arm IK or motion planning', 'No grasp stability or task execution certification',
                     'Images overlay alternatives; incompatible openings displayed at the physical 70 mm limit'],
        layout=args.layout, style=args.style, seed=0, passed=all(r['passed'] for r in reports), reports=reports)
    (args.output/'validation.json').write_text(json.dumps(result, indent=2)+'\n')
    links = '\n'.join(f"<h2>{r['task']} / {r['target_id']}</h2><p>{sum(c['passed'] for c in r['candidates'])}/3 endpoints pass</p><img loading='lazy' src='{r['image']}' style='width:100%'>" for r in reports)
    (args.output/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Workstation candidates</title><body style="background:#17202b;color:white;font-family:sans-serif"><h1>Three Piper candidates per target</h1><p>Static endpoint screening; not arm reachability or grasp certification.</p>'+links)


if __name__ == '__main__':
    main()
