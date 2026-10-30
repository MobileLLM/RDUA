"""Versioned, task-relative TCP annotations (metres, wxyz quaternions)."""
import json
from pathlib import Path
import numpy as np

DIRECTORY = Path(__file__).parent


def target_tolerances(target):
    """Return validated position (metres) and orientation (radians) limits."""
    values = []
    for key, default in [('position_error_tol', .005), ('orientation_error_tol', .05)]:
        value = target.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value < 0:
            raise ValueError(f'{key} must be a finite non-negative number')
        values.append(float(value))
    return tuple(values)


def candidate_poses(target):
    """Return ordered alternatives; legacy catalogs have one candidate."""
    poses = target.get('candidate_poses', [target.get('pose')])
    if not isinstance(poses, list) or not poses:
        raise ValueError('candidate_poses must be a non-empty list')
    for pose in poses:
        try:
            p = np.asarray(pose['position_m'], dtype=float)
            q = np.asarray(pose['quaternion_wxyz'], dtype=float)
            valid = (p.shape == (3,) and q.shape == (4,) and
                     np.isfinite(p).all() and np.isfinite(q).all() and
                     np.isclose(np.linalg.norm(q), 1))
        except (KeyError, TypeError, ValueError):
            valid = False
        if not valid:
            raise ValueError(f'Invalid candidate pose: {target.get("id")}')
    return poses


def catalog_path(task, suite=None):
    """Locate a catalog in its numbered benchmark suite directory."""
    from byorobotsim.envs.task._suites import SUITE_DIRECTORIES
    if not task or Path(task).name != task or task in {'.', '..'}:
        raise ValueError(f'Invalid task ID: {task}')
    if suite is not None:
        if suite not in SUITE_DIRECTORIES:
            raise ValueError(f'Unknown suite: {suite}')
        return DIRECTORY / SUITE_DIRECTORIES[suite] / (task + '.json')
    paths = list(DIRECTORY.glob(f'[0-9][0-9]_*/{task}.json'))
    if len(paths) != 1:
        raise ValueError(f'Expected one target catalog for {task}, found {len(paths)}')
    return paths[0]


def load_task_targets(task, *, workspace_type='workstation_desk', suite=None):
    path = catalog_path(task, suite)
    if not path.is_file():
        raise ValueError(f'No target catalog for {task}; author {path}')
    result = json.loads(path.read_text())
    if result['task'] != task:
        raise ValueError('Target task does not match catalog filename')
    if result['workspace_type'] != workspace_type:
        raise ValueError('Target workspace does not match task')
    ids = set()
    for target in result['targets']:
        if target['id'] in ids or not target['description']:
            raise ValueError('Targets need unique IDs and descriptions')
        ids.add(target['id'])
        target['position_error_tol'], target['orientation_error_tol'] = target_tolerances(target)
        candidate_poses(target)
    return result
