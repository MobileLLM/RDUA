"""Author canonical pantry, wardrobe and laboratory endpoint catalogs.

Run with uv run python -m codesign.targets.author_assistants.
These are geometry annotations; execution evidence is produced separately.
"""
import json
import os
os.environ.setdefault("MUJOCO_GL", "egl")
from random import Random
from types import SimpleNamespace
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace_library import resolve_workspace
from byorobotsim.sim.gym.task import compose_task_workspace
from codesign.targets import catalog_path
from codesign.targets.fixtures import interaction_pose
from codesign.tools.scene import entity_body, scene_helpers
from codesign.tools.geometry import geom_mesh

SUITES = ('pantry_assistant', 'wardrobe_assistant', 'laboratory_assistant')


def access_joints(workspace, region_id):
    frame = workspace.regions[region_id].frame
    entity, link = frame.entity_id, frame.link_id
    if entity in ('refrigerator', 'microwave', 'cabinet_left', 'incubator'):
        return [(entity, 'door_hinge')]
    if entity == 'drawer_cabinet':
        return [(entity, link + '_slide')]
    if entity == 'dressing_table' and link in ('drawer_left', 'drawer_right'):
        return [(entity, link + '_slide')]
    if entity == 'wardrobe':
        # Left-side shelf slots and rod are accessed with the left door slid right.
        return [(entity, 'door_left_slide')]
    if entity == 'overhead_cabinet':
        # Use the left half; both sliding doors cannot simultaneously clear it.
        return [(entity, 'left_slide')]
    return []


def fixture_targets(workspace, entity, joint_id, *, control=False):
    root = ET.parse(workspace.articulations[entity].source.sapien_path)
    joint = root.find(f"joint[@name='{joint_id}']")
    link = joint.find('child').get('link')
    role = 'control' if control else 'handle'
    _, _, opening = interaction_pose(workspace, entity, link, role)
    result = []
    for fraction, label in [(0, 'released' if control else 'closed'), (1, 'activated' if control else 'open')]:
        result.append(dict(id=f'{entity}_{joint_id}_{label}', kind='articulation',
            description=f'{label.capitalize()} endpoint of {entity}/{joint_id}; ' +
                        ('operate after placement and required fixture closure' if control else 'also used in reverse for closure'),
            frame=dict(entity_id=entity, link_id=link, interaction=role),
            pose=dict(position_m=[0, 0, 0], quaternion_wxyz=[1, 0, 0, 0]),
            opening_m=0. if joint_id == 'brew_button' else opening,
            scene_state=[dict(entity_id=entity, joint_id=joint_id, fraction=fraction)],
            position_error_tol=.002 if control else .008,
            orientation_error_tol=.05 if control else float(np.deg2rad(10))))
    return result


def author_catalog(cls, document, workspace, model, data):
    owner = SimpleNamespace(workspace=workspace, model=model, data=data)
    targets, joints = [], []
    if hasattr(cls, 'FIXTURE_ID'):
        joints.append((cls.FIXTURE_ID, cls.JOINT_ID))
    selected = getattr(cls, 'OBJECT_IDS', (getattr(cls, 'OBJECT_ID', None),))
    objects = [obj for obj in document['scenario'].get('objects', []) if obj['id'] in selected]
    for obj in objects:
        for region in (obj['placement']['region'], cls.GOAL_REGION):
            joints.extend(access_joints(workspace, region))
    joints = list(dict.fromkeys(joints))
    for entity, joint in joints:
        targets.extend(fixture_targets(workspace, entity, joint))
    for index, obj in enumerate(objects):
        identifier = obj['id']
        body = entity_body(owner, identifier)
        points = []
        for geom in range(model.ngeom):
            if model.geom_bodyid[geom] == body and (model.geom_contype[geom] or model.geom_conaffinity[geom]):
                points.extend((geom_mesh(model, data, geom).vertices - data.xpos[body]) @ data.xmat[body].reshape(3, 3))
        points = np.asarray(points)
        lo, hi = points.min(0), points.max(0)
        center = (lo + hi) / 2
        axis = int(np.argmin((hi - lo)[:2]))
        rotation = np.diag([1., -1., -1.])
        if axis == 1:
            rotation = Rotation.from_euler('z', np.pi / 2).as_matrix() @ rotation
        grasp = center.copy()
        opening = float(hi[axis] - lo[axis] + .004)
        # Grasp the narrow neck/cap of tall vessels, above the rack aperture.
        if identifier in ('test_tube', 'reagent_bottle', 'erlenmeyer_flask'):
            grasp[2] = hi[2] - .015
            section = points[points[:, 2] >= hi[2] - .03]
            if len(section):
                opening = float(np.ptp(section[:, axis]) + .004)
        if identifier == 'hanger':
            # Pinch the straight central stem, leaving the hook unobstructed.
            grasp = np.array([0., 0., .10])
            rotation = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
            opening = .02
        common = dict(frame=dict(entity_id=identifier),
            pose=dict(position_m=grasp.tolist(), quaternion_wxyz=Rotation.from_matrix(rotation).as_quat()[[3, 0, 1, 2]].tolist()),
            opening_m=opening, collision_bounds_m=[lo.tolist(), hi.tolist()])
        def states(region):
            return [dict(entity_id=e, joint_id=j, fraction=1) for e, j in access_joints(workspace, region)]
        targets.append(dict(id=identifier + '_grasp', kind='grasp', description=f'Grasp {identifier} at its source with access fixtures open',
            object_state=dict(kind='spawn'), scene_state=states(obj['placement']['region']),
            position_error_tol=.005 if identifier == 'test_tube' else .01,
            orientation_error_tol=float(np.deg2rad(10 if identifier == 'test_tube' else 15)), **common))
        goal = cls.GOAL_REGION
        placement = [-float(center[0]), -float(center[1]), -float(lo[2])]
        if goal.startswith('overhead_'):
            placement[0] = -.32  # unobstructed left half of sliding cabinet
        if goal == 'sample_area':
            placement[0] = -.18  # clear the rack footprint
        if goal == 'rod_target':
            placement = [0., 0., -.184]  # hook center at rod Z - 4 mm
        if getattr(cls, 'MODE', '') == 'stack':
            placement[2] += index * float(hi[2] - lo[2])
        precision = goal in ('sample_rack_socket', 'rod_target') or getattr(cls, 'MODE', '') == 'stack'
        targets.append(dict(id=identifier + '_place', kind='place', description=f'Place {identifier} in {goal}' + (' as part of the ordered bowl stack' if getattr(cls, 'MODE', '') == 'stack' else ' and release'),
            object_state=dict(kind='placement', region_id=goal, position_m=placement, quaternion_wxyz=[1, 0, 0, 0]),
            scene_state=states(goal), position_error_tol=.003 if precision else .08,
            orientation_error_tol=float(np.deg2rad(5 if precision else 20)), **common))
    control = getattr(cls, 'CONTROL', None)
    if control:
        entity, joint = ('microwave', 'power_knob') if control == 'microwave' else ('coffee_machine', 'brew_button')
        targets.extend(fixture_targets(workspace, entity, joint, control=True))
    return dict(task=cls.TASK_ID, workspace_type=document['workspace_type'],
        frame_convention='reference_T_tcp; metres; wxyz; Piper world-link TCP offset [0,0,0.13]',
        annotation_status='geometry_authored_unverified', scene_scope='canonical_task_yaml; not randomized Gym resets',
        targets=targets)


def main():
    for suite in SUITES:
        for cls in TASK_REGISTRY[suite]:
            path, = (cls.ENV_ROOT / 'task').rglob(cls.TASK_ID + '.yaml')
            document = load_validated_document(path, schema_name='task.schema.yaml')
            workspace, _ = resolve_workspace(cls.ENV_ROOT / 'workspace', document['workspace_type'],
                workspace_layout='layout01', workspace_style='style01', rng=Random(0))
            workspace = compose_task_workspace(workspace, document, path)
            model, data = scene_helpers().build_scene(workspace, 96, 96)
            catalog = author_catalog(cls, document, workspace, model, data)
            destination = catalog_path(cls.TASK_ID, suite)
            previous = {t['id']: t for t in json.loads(destination.read_text())['targets']} if destination.exists() else {}
            for target in catalog['targets']:
                for key in ('position_error_tol', 'orientation_error_tol'):
                    target[key] = previous.get(target['id'], {}).get(key, target[key])
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(json.dumps(catalog, indent=2) + '\n')
            print(suite, cls.TASK_ID, len(catalog['targets']), flush=True)


if __name__ == '__main__':
    main()
