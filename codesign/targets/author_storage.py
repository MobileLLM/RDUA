"""Author storage-room endpoints for the canonical YAML scenes used by codesign.

Run: uv run python -m codesign.targets.author_storage
"""
import json
import math

from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim.core.document_validation import load_validated_document
from codesign.targets import catalog_path


def author_catalog(task_cls, document):
    """Use manifest sizes and source regions, not randomized Gym reset goals."""
    objects = document['scenario']['objects']
    selected = objects
    if getattr(task_cls, 'RESTOCK_RACK', False):
        color = task_cls.TARGET_COLOR
        selected = [obj for obj in objects if obj['id'].startswith(color + '_')
                    and obj['placement']['region'] == f'container_{color}_interior']
        if len(selected) != 1:
            raise ValueError('Restocking requires exactly one requested bin cube')
    targets = []
    for index, obj in enumerate(selected):
        identifier = obj['id']
        size = obj['box']['size_m']
        half = [value / 2 for value in size]
        x = 0.0
        if getattr(task_cls, 'RESTOCK_RACK', False):
            occupied = {other['placement']['region'] for other in objects
                        if other['id'].startswith(task_cls.TARGET_COLOR + '_')
                        and other['placement']['region'].startswith('rack_')}
            rack, = {region.rsplit('_', 1)[0] for region in occupied}
            goal, = {f'{rack}_{level}' for level in task_cls.LEVELS} - occupied
        elif getattr(task_cls, 'SWAP_LEVELS', False):
            other = objects[1 - index]
            goal = other['placement']['region']
            # Leave space for the original occupant in isolated endpoint checks.
            x = -.10 if other['placement'].get('offset_m', [0])[0] >= 0 else .10
        else:
            goal = f'container_{identifier.split("_", 1)[0]}_interior'
            # Separate landing spots for the three cubes sharing a bin.
            if not task_cls.MIXED_COLORS:
                x = (index - 1) * .07
        common = dict(
            frame=dict(entity_id=identifier),
            pose=dict(position_m=[0, 0, 0], quaternion_wxyz=[0, 1, 0, 0]),
            opening_m=round(size[0] + .004, 6), scene_state=[],
            collision_bounds_m=[[-value for value in half], half],
            position_error_tol=.01, orientation_error_tol=float(math.radians(15)),
        )
        targets.append(dict(id=identifier + '_grasp', kind='grasp',
                            description=f'Grasp {identifier} at its canonical source',
                            object_state=dict(kind='spawn'), **common))
        common = dict(common, position_error_tol=.08,
                      orientation_error_tol=math.radians(60 if goal.startswith('container_') else 20))
        targets.append(dict(id=identifier + '_place', kind='place',
                            description=f'Place {identifier} on/in {goal} and release',
                            object_state=dict(kind='placement', region_id=goal,
                                              position_m=[x, 0, half[2]],
                                              quaternion_wxyz=[1, 0, 0, 0]), **common))
    return dict(task=task_cls.TASK_ID, workspace_type='storage_room',
                frame_convention='reference_T_tcp; metres; wxyz; Piper world-link TCP offset [0,0,0.13]',
                annotation_status='geometry_authored_unverified',
                scene_scope='canonical_task_yaml; not randomized Gym resets', targets=targets)


def main():
    for task_cls in TASK_REGISTRY['storage_assistant']:
        path, = (task_cls.ENV_ROOT / 'task').rglob(task_cls.TASK_ID + '.yaml')
        document = load_validated_document(path, schema_name='task.schema.yaml')
        catalog = author_catalog(task_cls, document)
        destination = catalog_path(task_cls.TASK_ID, 'storage_assistant')
        destination.parent.mkdir(parents=True, exist_ok=True)
        previous = {t['id']: t for t in json.loads(destination.read_text())['targets']} if destination.exists() else {}
        for target in catalog['targets']:
            for key in ('position_error_tol', 'orientation_error_tol'):
                target[key] = previous.get(target['id'], {}).get(key, target[key])
        destination.write_text(json.dumps(catalog, indent=2) + '\n')


if __name__ == '__main__':
    main()
