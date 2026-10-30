"""Render workstation target TCP frames through the three workspace cameras.

Run with MUJOCO_GL=egl uv run python -m codesign.targets.render_frames.
"""
import argparse
import hashlib
import html
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from byorobotsim.sim.engines.base.naming import scene_camera
from codesign.targets import candidate_poses, catalog_path
from codesign.targets.verify import QuietViewer
from codesign.tools import DesignTools
from codesign.tools.scene import matrix
from codesign.tools.target_resolution import resolve_target


def render(model, data, markers, path, title, subtitle, size):
    option = mujoco.MjvOption()
    option.geomgroup[3:] = 0
    option.label = mujoco.mjtLabel.mjLABEL_SELECTION
    image = Image.new('RGB', (3 * size, size + 100), '#17202b')
    draw = ImageDraw.Draw(image)
    draw.text((12, 10), title, fill='white')
    draw.text((12, 32), subtitle, fill='white')
    draw.text((12, 54), 'TCP axes: X red | Y green | Z blue | axis length 8 cm', fill='white')
    with mujoco.Renderer(model, height=size, width=size) as renderer:
        for camera_index in range(1, 4):
            camera = f'camera_{camera_index}'
            renderer.update_scene(data, camera=scene_camera(camera), scene_option=option)
            for label, pose in markers:
                position = np.asarray(pose['position_m'])
                rotation = matrix(pose['quaternion_wxyz'])
                for axis, color in enumerate(np.eye(3)):
                    if renderer.scene.ngeom >= renderer.scene.maxgeom:
                        raise RuntimeError('Too many target frame markers')
                    geom = renderer.scene.geoms[renderer.scene.ngeom]
                    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW,
                                       np.zeros(3), position, np.eye(3).ravel(),
                                       np.r_[color, 1].astype(np.float32))
                    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW,
                                         .003, position, position + .08 * rotation[:, axis])
                    if axis == 2:
                        geom.label = label
                    renderer.scene.ngeom += 1
            image.paste(Image.fromarray(renderer.render().copy()), ((camera_index - 1) * size, 100))
            draw.text(((camera_index - 1) * size + 12, 78), camera, fill='white')
    image.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).parent / '02_workstation_assistant/render')
    parser.add_argument('--task', default='all')
    parser.add_argument('--layout', default='layout01')
    parser.add_argument('--style', default='style01')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--size', type=int, default=800)
    args = parser.parse_args()
    catalogs = sorted((Path(__file__).parent / '02_workstation_assistant').glob('*.json'))
    catalogs = [p for p in catalogs if args.task in ('all', p.stem)]
    if not catalogs:
        parser.error('No matching target catalogs')
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    for catalog in catalogs:
        with TemporaryDirectory() as temp:
            config = SimpleNamespace(output=Path(temp), suite='workstation_assistant', task=catalog.stem,
                                     layout=args.layout, style=args.style, seed=args.seed,
                                     image_size=args.size, max_robots=4, max_modules=120)
            owner = DesignTools(config, QuietViewer())
            try:
                owner.model.vis.global_.offwidth = max(args.size, owner.model.vis.global_.offwidth)
                owner.model.vis.global_.offheight = max(args.size, owner.model.vis.global_.offheight)
                overview = []
                entries = []
                for target in owner.targets['targets']:
                    states = [resolve_target(owner, target['id'], i)
                              for i in range(len(candidate_poses(target)))]
                    markers = [(target['id'] if i == 0 else '', resolved['pose_world'])
                               for i, (_, resolved) in enumerate(states)]
                    overview.append((target['id'], states[0][1]['pose_world']))
                    filename = f"{catalog.stem}__{target['id']}.png"
                    render(owner.model, states[0][0], markers, args.output / filename,
                           f"{catalog.stem} / {target['id']}",
                           'Required target state | C0 nominal; C1/C2 alternative orientations', args.size)
                    entries.append(dict(target_id=target['id'], image=filename,
                                        candidates=[r for _, r in states]))
                filename = f'{catalog.stem}__all_targets.png'
                render(owner.model, owner.data, overview, args.output / filename, catalog.stem,
                       'All nominal target frames | initial scene; frames resolved in their individual required states', args.size)
                reports.append(dict(task=catalog.stem, overview=filename, targets=entries,
                                    catalog_sha256=hashlib.sha256(catalog.read_bytes()).hexdigest()))
                print(f'{catalog.stem}: {len(entries)} targets rendered', flush=True)
            finally:
                owner.close()
    manifest = dict(layout=args.layout, style=args.style, seed=args.seed,
                    cameras=['camera_1', 'camera_2', 'camera_3'], axis_length_m=.08,
                    note='Visualization only; candidate frames overlap and are depth-occluded by scene geometry.',
                    reports=reports)
    (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    sections = []
    for report in reports:
        sections.append(f"<h2>{html.escape(report['task'])}</h2><img src='{report['overview']}'>")
        for target in report['targets']:
            sections.append(f"<h3>{html.escape(target['target_id'])}</h3><img loading='lazy' src='{target['image']}'>")
    (args.output / 'index.html').write_text(
        '<!doctype html><meta charset="utf-8"><title>Workstation target frames</title>'
        '<style>body{background:#17202b;color:white;font-family:sans-serif}img{width:100%}</style>'
        '<h1>Workstation target frames</h1><p>Each image: camera_1, camera_2, camera_3. '
        'X red, Y green, Z blue. Overviews show nominal frames in the initial scene; '
        'individual images show all candidates in their required target state. '
        f'{html.escape(args.layout)} / {html.escape(args.style)} / seed {args.seed}.</p>'
        + '\n'.join(sections))


if __name__ == '__main__':
    main()
