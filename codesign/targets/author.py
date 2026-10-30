"""Regenerate workstation annotations from asset collision bounds, then verify separately.

Run: uv run python -m codesign.targets.author
"""
import argparse
import json
from pathlib import Path
from random import Random
from types import SimpleNamespace
import re
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace_library import resolve_workspace
from byorobotsim.sim.gym.task import compose_task_workspace
from codesign.targets import catalog_path
from codesign.tools.scene import entity_body, scene_helpers


def add_candidates(target):
    """Author three approach alternatives without exceeding Piper jaw travel.

    A solid object too thick on every axis remains explicitly incompatible.
    Thickness pinches still require independent support-clearance validation.
    """
    base = Rotation.from_quat(target['pose']['quaternion_wxyz'], scalar_first=True)
    if target.get('approach') == 'shelf_side':
        top = Rotation.from_matrix(np.diag([1., -1., -1.]))
        target['candidate_poses'] = [dict(position_m=list(target['pose']['position_m']),
            quaternion_wxyz=r.as_quat(scalar_first=True).tolist())
            for r in (base, top, Rotation.from_euler('z', 90, degrees=True) * top)]
        target['candidate_notes'] = ('C0 is a centered horizontal side grasp aligned with the cube faces. '
            'C1/C2 are top-down alternatives, not physically certified; check shelf and arm clearance.')
        return
    if 'collision_bounds_m' in target:
        lo, hi = np.asarray(target['collision_bounds_m'])
        size = hi - lo
        if target['opening_m'] > .07 and size.min() + .004 <= .07:
            axis = int(np.argmin(size))
            x = np.eye(3)[axis]
            z = np.array([0., 1., 0.]) if axis != 1 else np.array([0., 0., -1.])
            base = Rotation.from_matrix(np.column_stack((x, np.cross(z, x), z)))
            p = (lo + hi) / 2
            if axis != 1:
                p[1] = lo[1] + .012
            target['pose'] = dict(position_m=p.tolist(), quaternion_wxyz=base.as_quat(scalar_first=True).tolist())
            target['opening_m'] = float(size[axis] + .004)
        axis, angle = 'x', 30
        target['candidate_notes'] = ('Nominal and +/-30 degree local-X approach rolls preserve the jaw closing axis and required opening. '
            'Support and fixture clearance must be validated for each candidate.')
        if target['opening_m'] > .07:
            target['candidate_notes'] = ('Incompatible: solid collision box is wider than 70 mm in every dimension. '
                'No full-width Piper parallel-jaw grasp; retained explicitly rather than clamping the requested opening.')
    else:
        axis, angle = 'y', 20
        target['candidate_notes'] = ('Three approach orientations about the same TCP: nominal, negative local-Y tilt, positive local-Y tilt. '
            'Shared scene state, opening, and tolerances; geometry proposals, not certified grasps.')
    target['candidate_poses'] = [dict(position_m=list(target['pose']['position_m']),
        quaternion_wxyz=(base * Rotation.from_euler(axis, a, degrees=True)).as_quat(scalar_first=True).tolist())
        for a in (0, -angle, angle)]


def main():
    """Regenerate selected catalogs from the current task-local collision geometry."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tasks', nargs='+', help='Only regenerate these task IDs')
    args = parser.parse_args()
    known = {cls.TASK_ID for cls in TASK_REGISTRY['workstation_assistant']}
    if args.tasks and set(args.tasks) - known:
        parser.error(f'Unknown tasks: {sorted(set(args.tasks) - known)}')
    for cls in TASK_REGISTRY['workstation_assistant']:
        if args.tasks and cls.TASK_ID not in args.tasks:
            continue
        path = next((cls.ENV_ROOT / 'task').rglob(cls.TASK_ID + '.yaml'))
        task = load_validated_document(path, schema_name='task.schema.yaml')
        workspace, _ = resolve_workspace(cls.ENV_ROOT / 'workspace', task['workspace_type'], workspace_layout='layout01', workspace_style='style01', rng=Random(0))
        workspace = compose_task_workspace(workspace, task, path)
        model, data = scene_helpers().build_scene(workspace, 96, 96)
        owner = SimpleNamespace(workspace=workspace, model=model, data=data)
        targets = []
        task_id = cls.TASK_ID
        drawer = next((name for key, name in [('drawer1', 'top'), ('drawer2', 'middle'), ('drawer3', 'bottom'), ('top_drawer', 'top'), ('middle_drawer', 'middle'), ('bottom_drawer', 'bottom')] if key in task_id), None)
        states = []
        if drawer:
            for fraction, suffix in [(0, 'closed'), (1, 'open')]:
                states = [dict(entity_id='drawer_unit', joint_id=drawer + '_slide', fraction=fraction)]
                targets.append(dict(id=f'{drawer}_drawer_{suffix}', description=f'Grasp {drawer} drawer handle at its {suffix} endpoint',
                    kind='articulation', frame=dict(entity_id='drawer_unit', link_id=drawer, collision_name='pull_collision'),
                    pose=dict(position_m=[0, .0075, .01299038105676658], quaternion_wxyz=[.6830127018922192, -.18301270189221935, -.18301270189221935, -.6830127018922192]),
                    opening_m=.06, scene_state=states))
        for obj in task['scenario'].get('objects', []):
            if obj['id'] == 'lamp':
                continue
            body = entity_body(owner, obj['id'])
            points = []
            from codesign.tools.geometry import geom_mesh
            for i in range(model.ngeom):
                if model.geom_bodyid[i] == body and (model.geom_contype[i] or model.geom_conaffinity[i]):
                    mesh = geom_mesh(model, data, i)
                    points.extend((mesh.vertices - data.xpos[body]) @ data.xmat[body].reshape(3, 3))
            points = np.asarray(points)
            lo, hi = points.min(0), points.max(0)
            center = (lo + hi) / 2
            # Jaw X follows the smaller horizontal object dimension, approach -Z.
            axis = 0 if np.isclose(hi[0] - lo[0], hi[1] - lo[1]) else int(np.argmin((hi - lo)[:2]))
            rotation = np.diag([1., -1., -1.])
            if axis == 1:
                rotation = Rotation.from_euler('z', np.pi / 2).as_matrix() @ rotation
            x, y, z, w = Rotation.from_matrix(rotation).as_quat()
            grasp_center = center.copy()
            pose = dict(position_m=grasp_center.tolist(), quaternion_wxyz=[w, x, y, z])
            # Mesh floats can differ by nanometres; round to micrometres without
            # clamping genuinely oversized objects to the hardware limit.
            opening = round(float(hi[axis] - lo[axis] + .004), 6)
            common = dict(frame=dict(entity_id=obj['id']), pose=pose, opening_m=opening, scene_state=states,
                          collision_bounds_m=[lo.tolist(), hi.tolist()])
            label = getattr(cls, 'OBJECT_LABEL', 'cyan cube')
            # Object-relative approaches follow each task's authored yaw so
            # the jaws remain parallel to the cube faces.
            shelf_pickup = obj['placement']['region'].startswith('shelf_')
            grasp_rotation = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]]) if shelf_pickup else rotation
            grasp_pose = dict(position_m=grasp_center.tolist(),
                              quaternion_wxyz=Rotation.from_matrix(grasp_rotation).as_quat(scalar_first=True).tolist())
            targets.append(dict(id=obj['id'] + '_grasp', kind='grasp', description=f'Grasp the {label}',
                object_state=dict(kind='spawn'), **{**common, 'pose': grasp_pose}))
            if shelf_pickup:
                targets[-1]['approach'] = 'shelf_side'
                targets[-1]['description'] = f'Grasp the {label} from the side at its center, lift slightly, then withdraw from the shelf'
            source = path.with_suffix('.py').read_text()
            goal = re.search(r'GOAL_REGION = "([^"]+)"', source).group(1)
            placement = [-float(center[0]), -float(center[1]), -float(lo[2])]
            description = f'Place the {label} on/in {goal} and release'
            if goal.startswith('drawer_'):
                # Use the exposed front portion, clear of the cabinet above.
                placement[1] -= .08
            if task_id == 'throw_cyan_cube_to_trash':
                # The goal region is on the bin floor; release above its rim.
                placement[2] += cls.CONTAINER_HEIGHT_M + .05
                description = 'Release the cyan cube above the center of the trash bin opening, with its bottom 5 cm above the rim'
            targets.append(dict(id=obj['id'] + '_place', kind='place', description=description,
                object_state=dict(kind='placement', region_id=goal, position_m=placement, quaternion_wxyz=[1, 0, 0, 0]), **common))
        if task_id == 'turn_off_lamp':
            for fraction, suffix in [(1, 'on'), (0, 'off')]:
                targets.append(dict(id='lamp_' + suffix, description=f'Contact rocker at the {suffix} endpoint', kind='articulation',
                    frame=dict(entity_id='lamp', link_id='switch'), pose=dict(position_m=[0, .009, .006], quaternion_wxyz=[0, 1, 0, 0]), opening_m=0.,
                    scene_state=[dict(entity_id='lamp', joint_id='switch_hinge', fraction=fraction)]))
        result = dict(task=task_id, workspace_type=task['workspace_type'], frame_convention='reference_T_tcp; metres; wxyz; Piper world-link TCP offset [0,0,0.13]',
                      annotation_status='geometry_authored_unverified', targets=targets)
        if not targets:
            result['no_targets_reason'] = 'Hold-pose task has no manipulation targets.'
        destination = catalog_path(task_id, 'workstation_assistant')
        destination.parent.mkdir(parents=True, exist_ok=True)
        previous = {t['id']: t for t in json.loads(destination.read_text())['targets']} if destination.exists() else {}
        for target in targets:
            old = previous.get(target['id'], {})
            target['position_error_tol'] = old.get('position_error_tol', .005)
            target['orientation_error_tol'] = old.get('orientation_error_tol', .05)
            add_candidates(target)
        destination.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
