"""Verify catalog coverage and every endpoint in compiled benchmark scene variants.

This checks frame/state/geometry consistency, not physical execution or arm IK.
Run: uv run python -m codesign.targets.validate --all-variants --output PATH
"""
import argparse
import hashlib
import json
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from itertools import product
import numpy as np
from byorobotsim.envs.task.registry import TASK_REGISTRY
from codesign.targets import catalog_path, candidate_poses
from codesign.tools import DesignTools
from codesign.tools.scene import entity_body, matrix, region_pose
from codesign.tools.target_resolution import resolve_target
from codesign.targets.verify import QuietViewer

SUITES = ('workstation_assistant', 'pantry_assistant', 'wardrobe_assistant', 'storage_assistant', 'laboratory_assistant')


def check_geometry(owner):
    original = owner.data.qpos.copy()
    rows = []
    for target in owner.targets['targets']:
        for candidate_index in range(len(candidate_poses(target))):
            row = dict(target_id=target['id'], kind=target['kind'], candidate_index=candidate_index)
            try:
                data, resolved = resolve_target(owner, target['id'], candidate_index)
                assert np.isfinite(resolved['pose_world']['position_m']).all(), 'Non-finite world position'
                assert np.isclose(np.linalg.norm(resolved['pose_world']['quaternion_wxyz']), 1), 'Non-unit world quaternion'
                row['compatibility'] = resolved['compatibility']
                row['pose_world'] = resolved['pose_world']
                if target['kind'] == 'place':
                    recipe = target['object_state']
                    body = entity_body(owner, target['frame']['entity_id'])
                    p, q = region_pose(owner, data, recipe['region_id'])
                    local = matrix(q).T @ (data.xpos[body] - p)
                    np.testing.assert_allclose(local, recipe['position_m'], atol=1e-8)
                    corners = np.array(list(product(*zip(*target['collision_bounds_m']))))
                    world = corners @ data.xmat[body].reshape(3, 3).T + data.xpos[body]
                    local_corners = (world - p) @ matrix(q)
                    row['goal_bounds_m'] = [local_corners.min(0).tolist(), local_corners.max(0).tolist()]
                    if recipe['region_id'] == 'rod_target':
                        hook = matrix(q).T @ (data.xpos[body] + data.xmat[body].reshape(3, 3) @ [0, 0, .18] - p)
                        assert abs(hook[1]) < .012 and abs(hook[2] + .004) < .018, 'Hook misses rod'
                    else:
                        size = np.asarray(owner.workspace.regions[recipe['region_id']].size_m)
                        assert np.all(np.abs(local_corners[:, :2]) <= size / 2 + 1e-6), 'Object footprint exceeds goal region'
                        assert local_corners[:, 2].min() >= -.005, 'Object below support plane'
                row['passed'] = True
            except Exception as exc:
                row.update(passed=False, error=f'{type(exc).__name__}: {exc}')
            rows.append(row)
    np.testing.assert_array_equal(original, owner.data.qpos)
    return dict(task=owner.args.task, suite=owner.args.suite, layout=owner.args.layout, style=owner.args.style,
                catalog_sha256=hashlib.sha256(catalog_path(owner.args.task, owner.args.suite).read_bytes()).hexdigest(),
                passed=bool(rows) and all(row['passed'] for row in rows), checks=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', choices=(*SUITES, 'all'), default='all')
    parser.add_argument('--task', default='all')
    parser.add_argument('--all-variants', action='store_true')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    reports = []
    for suite in SUITES if args.suite == 'all' else (args.suite,):
        for cls in TASK_REGISTRY[suite]:
            if args.task != 'all' and cls.TASK_ID != args.task:
                continue
            for layout, style in product(range(1, 5), repeat=2) if args.all_variants else [(1, 1)]:
                with TemporaryDirectory() as temp:
                    config = SimpleNamespace(output=Path(temp), suite=suite, task=cls.TASK_ID,
                        layout=f'layout{layout:02}', style=f'style{style:02}', seed=0, image_size=96, max_robots=4, max_modules=120)
                    owner = None
                    try:
                        owner = DesignTools(config, QuietViewer())
                        report = check_geometry(owner)
                    except Exception as exc:
                        report = dict(task=cls.TASK_ID, suite=suite, layout=config.layout, style=config.style,
                                      passed=False, error=f'{type(exc).__name__}: {exc}')
                    finally:
                        if owner is not None:
                            owner.close()
                    reports.append(report)
            print(f'{suite}/{cls.TASK_ID}: {"passed" if all(r["passed"] for r in reports if r["task"] == cls.TASK_ID) else "failed"}', flush=True)
    if not reports:
        parser.error(f'No registered task matched {args.suite}/{args.task}')
    result = dict(method='Catalog coverage, isolated frame resolution, goal footprint and support-plane geometry; no arm IK or physics execution',
                  passed=all(r['passed'] for r in reports), reports=reports)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()
