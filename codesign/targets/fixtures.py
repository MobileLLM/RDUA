"""Resolve handle geometry from the selected fixture variant's URDF."""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation


def interaction_pose(workspace, entity, link, role='handle'):
    item = workspace.articulations[entity]
    root = ET.parse(item.source.sapien_path)
    collisions = root.findall(f"link[@name='{link}']/collision")
    if role == 'control':
        candidates = collisions
    else:
        candidates = [c for c in collisions if any(s in c.get('name', '') for s in
                      ('handle_collision', 'bridge_collision', 'pull_grip', 'grip_collision', 'brass_rail_collision', 'bow_2_collision'))
                      and not any(s in c.get('name', '') for s in ('stand', 'bracket'))]
        if not candidates and entity == 'incubator' and link == 'door':
            # Incubator URDF predates named collisions; identify its vertical bar.
            candidates = [c for c in collisions if c.find('geometry/box') is not None
                          and np.allclose(np.fromstring(c.find('geometry/box').get('size'), sep=' '), [.021, .025, .18])]
    if len(candidates) != 1:
        raise ValueError(f'Expected one {role} collision for {entity}/{link}, got {len(candidates)}')
    collision = candidates[0]
    origin = collision.find('origin')
    position = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ') * item.source.scale
    rotation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    box = collision.find('geometry/box')
    if box is not None:
        size = np.fromstring(box.get('size'), sep=' ') * item.source.scale
        long_axis = rotation[:, np.argmax(size)]
    else:
        cylinder = collision.find('geometry/cylinder')
        long_axis = rotation[:, 2]
        size = np.array([2 * float(cylinder.get('radius'))] * 2 + [float(cylinder.get('length'))]) * item.source.scale
    # All these fixtures face local -Y, except wardrobe/dressing-table fronts.
    approach = np.array([0., -1. if entity in ('wardrobe', 'dressing_table') else 1., 0.])
    jaw = np.cross(long_axis, approach)
    if np.linalg.norm(jaw) < .1:
        jaw = np.array([1., 0., 0.])
    jaw /= np.linalg.norm(jaw)
    basis = np.column_stack([jaw, np.cross(approach, jaw), approach])
    quaternion = Rotation.from_matrix(basis).as_quat()[[3, 0, 1, 2]]
    width = float(np.sum(np.abs(jaw @ rotation) * size))
    return position, quaternion, width + .004
