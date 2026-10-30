"""Persistent simulator and transactional implementations of view, submit and finish."""
from __future__ import annotations
import json
from pathlib import Path
from random import Random
import re
from types import SimpleNamespace
import mujoco
import numpy as np
import yaml
from .initial_pose import find_initial_pose, recover_self_collision
from byorobotsim.sim.core import CompositeRobot, RobotSpec
from byorobotsim.sim.gym.task import _initial_pose
from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig
from byorobotsim.sim.core.document_validation import load_validated_document
from byorobotsim.sim.core.workspace_library import resolve_workspace
from byorobotsim.sim.gym.task import compose_task_workspace
from codesign.targets import load_task_targets
from .scene import scene_helpers
from .spatial import SpatialTools
from .reachability import ReachabilityTools


class DesignTools:
    def __init__(self, args, viewer):
        self.args, self.viewer = args, viewer
        self.output = Path(args.output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.env = None
        self.revision = self.loaded_revision = self.image_sequence = 0
        self.valid = self.finished = False
        self.validation_result = None
        self.module_count = 0
        self.kinematics = {}
        self.spatial = SpatialTools(self)
        self.reachability = ReachabilityTools(self)
        tasks = {cls.TASK_ID: cls for cls in TASK_REGISTRY.get(args.suite, ())}
        if args.task not in tasks:
            raise ValueError(f'Unknown task {args.suite}/{args.task}')
        self.task_cls = tasks[args.task]
        path, = (self.task_cls.ENV_ROOT / 'task').rglob(args.task + '.yaml')
        self.task_document = load_validated_document(path, schema_name='task.schema.yaml')
        self.targets = load_task_targets(args.task, workspace_type=self.task_document['workspace_type'], suite=args.suite)
        workspace, _ = resolve_workspace(self.task_cls.ENV_ROOT / 'workspace', self.task_document['workspace_type'],
            workspace_layout=args.layout, workspace_style=args.style, rng=Random(args.seed))
        self.workspace = compose_task_workspace(workspace, self.task_document, path)
        self.model, self.data = scene_helpers().build_scene(self.workspace, args.image_size, args.image_size)
        self.context = dict(suite=args.suite, task=args.task, layout=args.layout, style=args.style, seed=args.seed,
            instruction=self.task_document.get('language', {}), max_robots=args.max_robots, max_modules=args.max_modules,
            targets=[{k: t[k] for k in ('id', 'description')} for t in self.targets['targets']],
            scope='Collision-aware endpoint reachability; physical task verification is separate')
        self.refresh()

    def regions(self):
        return self.spatial.regions()

    def refresh(self):
        self.camera_names = [self.model.camera(i).name for i in range(self.model.ncam)]
        self.viewer.scene(self.model, self.data, self.regions())

    def view(self, camera):
        if isinstance(camera, bool):
            raise ValueError('Camera ID must not be boolean')
        if isinstance(camera, int):
            if not 0 <= camera < self.model.ncam:
                raise ValueError('Camera ID out of range')
            camera = self.camera_names[camera]
        if isinstance(camera, str):
            return self.spatial.view_scene(camera=camera)
        if not isinstance(camera, dict) or set(camera) != {'look_at_m', 'distance', 'azimuth', 'elevation'}:
            raise ValueError('Free camera needs look_at_m, distance, azimuth and elevation')
        center = np.asarray(camera['look_at_m'], dtype=float)
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError('look_at_m must contain three finite numbers')
        distance, azimuth, elevation = (float(camera[k]) for k in ('distance', 'azimuth', 'elevation'))
        if not np.isfinite([distance, azimuth, elevation]).all() or not .1 <= distance <= 30 or not -90 <= elevation <= 90:
            raise ValueError('Invalid free camera bounds')
        selected = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(selected)
        selected.lookat[:], selected.distance = center, distance
        selected.azimuth, selected.elevation = azimuth, elevation
        return self.spatial.render(self.data, selected, settings=dict(camera='free', **camera))

    @staticmethod
    def contacts(model, data):
        mujoco.mj_forward(model, data)
        contacts = []
        for contact in data.contact:
            names = [model.body(int(model.geom_bodyid[g])).name or '' for g in contact.geom]
            if any(n.startswith('robot/') for n in names) and contact.dist < -.001:
                contacts.append(dict(bodies=names, penetration_m=float(-contact.dist)))
        return contacts

    def submit(self, robot_yaml, mount_yaml, assignments):
        self.revision += 1
        revision = self.output / f'revision_{self.revision:03d}'
        revision.mkdir()
        candidate = None
        preview = None
        preview_cameras = []
        images, camera_names = [], []
        preview_attempted = False

        def render_preview():
            nonlocal preview, preview_attempted
            preview_attempted = True
            preview = SimpleNamespace(model=candidate.runtime.model, data=candidate.runtime.data,
                workspace=candidate.workspace, env=candidate, args=self.args, output=self.output,
                image_sequence=self.image_sequence, loaded_revision=self.revision,
                viewer=SimpleNamespace(camera=lambda name, pixels: preview_cameras.append((name, pixels))),
                camera_names=[candidate.runtime.model.camera(i).name for i in range(candidate.runtime.model.ncam)])
            spatial = SpatialTools(preview)
            if not preview.camera_names:
                raise ValueError('The simulation scene has no cameras for submission previews')
            for name in preview.camera_names:
                images.append(spatial.view_scene(camera=name)['images'][0])
                camera_names.append(name)
            self.image_sequence = preview.image_sequence

        try:
            if not isinstance(robot_yaml, dict) or not 1 <= len(robot_yaml) <= self.args.max_robots:
                raise ValueError('Provide between one and max_robots hardware definitions')
            paths, documents = {}, {}
            for key, source in robot_yaml.items():
                if not isinstance(key, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]{0,63}', key):
                    raise ValueError('Hardware keys must be simple identifiers')
                paths[key] = revision / (key + '.yaml')
                paths[key].write_text(source)
                document = yaml.safe_load(source)
                if not isinstance(document, dict) or not isinstance(document.get('schema_version'), str):
                    raise ValueError("Robot YAML requires a quoted schema_version: '6.0'; provide a complete document with grid_unit, modules and connections")
                documents[key] = load_validated_document(paths[key], schema_name='robot.embodiment.schema.yaml')
            mount = revision / 'mount.yaml'
            mount.write_text(mount_yaml)
            document = yaml.safe_load(mount_yaml)
            if not isinstance(document, dict) or not isinstance(document.get('schema_version'), str):
                raise ValueError("Mount YAML requires a quoted schema_version: '1.0' and a nonempty robots mapping")
            manifest = load_validated_document(mount, schema_name='robot.mount.schema.yaml')
            if not 1 <= len(manifest['robots']) <= self.args.max_robots:
                raise ValueError('Mounted robot count exceeds budget or is empty')
            module_count = sum(len(documents[item['robot']]['modules']) for item in manifest['robots'].values())
            if module_count > self.args.max_modules:
                raise ValueError('Instantiated module count exceeds budget')
            # The constructor checks FCL self contacts before a MuJoCo runtime
            # exists. Repair these first so scene-level recovery is reachable.
            robot_yaml = dict(robot_yaml)
            repaired_self = False
            for rid, item in manifest['robots'].items():
                key = item['robot']
                spec = RobotSpec.from_yaml(paths[key])
                robot = CompositeRobot.from_spec(spec)
                pose = _initial_pose(robot, spec.initial_pose_rad, item.get('initial_pose_rad', {}))
                recovered = recover_self_collision(robot, pose, self.args.seed)
                if recovered is None:
                    raise ValueError(f'Initial robot self-collisions for {rid}: no collision-free '
                                     'initial pose found within the search budget (2048 candidates)')
                if recovered != pose:
                    item['initial_pose_rad'] = dict(recovered.positions_rad)
                    repaired_self = True
            if repaired_self:
                mount_yaml = yaml.safe_dump(manifest, sort_keys=False)
                mount.write_text(mount_yaml)
            def build_candidate():
                return self.task_cls(robot_path=paths, mount_path=mount,
                    workspace_layout=self.args.layout, workspace_style=self.args.style, workspace_seed=self.args.seed,
                    engine='mujoco', sim_config=SimulationConfig(headless=True),
                    gym_config=RobotGymnasiumConfig(enable_visual=False, image_size=self.args.image_size))

            candidate = build_candidate()
            candidate.reset(seed=self.args.seed)
            collisions = self.contacts(candidate.runtime.model, candidate.runtime.data)
            if collisions:
                poses = find_initial_pose(candidate, self.contacts, self.args.seed)
                if poses is None:
                    raise ValueError('Initial robot collisions: no collision-free initial pose found within '
                                     f'the search budget (2048 candidates): {json.dumps(collisions[:20])}')
                updated = set()
                for rid, pose in poses.items():
                    item = manifest['robots'][rid]
                    key = item['robot']
                    if key not in updated:
                        documents[key].setdefault('initial_pose_rad', {}).update(pose)
                        updated.add(key)
                    item.setdefault('initial_pose_rad', {}).update(pose)
                robot_yaml = dict(robot_yaml)
                for key in updated:
                    robot_yaml[key] = yaml.safe_dump(documents[key], sort_keys=False)
                    paths[key].write_text(robot_yaml[key])
                mount_yaml = yaml.safe_dump(manifest, sort_keys=False)
                mount.write_text(mount_yaml)
                candidate.close()
                candidate = None
                candidate = build_candidate()
                candidate.reset(seed=self.args.seed)
                collisions = self.contacts(candidate.runtime.model, candidate.runtime.data)
                if collisions:
                    raise ValueError(f'Initial robot collisions after reloading recovered pose: {json.dumps(collisions[:20])}')
            # Prepare before committing: a failed registration cannot replace the live design.
            from .kinematics import register_design
            registrations = register_design(self, candidate, revision)
            render_preview()
        except Exception as exc:
            preview_error = None
            if candidate is not None and not preview_attempted:
                try:
                    render_preview()
                except Exception as render_exc:
                    preview_error = f'{type(render_exc).__name__}: {render_exc}'
            if preview is not None:
                self.image_sequence = preview.image_sequence
            if candidate is not None:
                candidate.close()
            result = dict(valid=False, satisfied=False, status='rejected', attempted_revision=self.revision,
                          revision=self.loaded_revision, error=f'{type(exc).__name__}: {exc}',
                          images=images, camera_names=camera_names,
                          design=dict(robot_yaml=robot_yaml, mount_yaml=mount_yaml, assignments=assignments))
            if preview_error is not None:
                result['preview_error'] = preview_error
        else:
            old = self.env
            self.env, self.workspace = candidate, candidate.workspace
            self.model, self.data = candidate.runtime.model, candidate.runtime.data
            self.loaded_revision = self.revision
            self.valid, self.finished = True, False
            self.validation_result = None
            self.module_count = module_count
            self.kinematics = registrations
            self.reachability.results.clear()
            (self.output / 'result.json').unlink(missing_ok=True)
            if old is not None:
                old.close()
            self.refresh()
            for name, pixels in preview_cameras:
                self.viewer.camera(name, pixels)
            result = dict(valid=True, status='spawned', revision=self.loaded_revision,
                module_count=self.module_count, robot_ids=list(candidate.robots), kinematics=registrations, images=images,
                camera_names=camera_names,
                design=dict(robot_yaml=robot_yaml, mount_yaml=mount_yaml, assignments=assignments),
                checks=['schema', 'assembly', 'mount fit', 'initial active contacts'])
            result.update(self._check_reachability(assignments))
        (revision / 'submission_result.json').write_text(json.dumps(result, indent=2))
        return result

    def _check_reachability(self, assignments):
        self.finished = False
        self.validation_result = None
        (self.output / 'result.json').unlink(missing_ok=True)
        ids = [t['id'] for t in self.targets['targets']]
        if not isinstance(assignments, dict):
            return dict(status='invalid_assignment', satisfied=False, revision=self.loaded_revision,
                        error='assignments must map target IDs to robot IDs',
                        targets=[dict(target_id=i, satisfied=False, status='not_checked') for i in ids])
        missing = sorted(set(ids) - assignments.keys())
        extra = sorted(assignments.keys() - set(ids))
        unknown = {key: value for key, value in assignments.items()
                   if not isinstance(value, str) or self.env is None or value not in self.env.robots}
        errors = dict(missing_targets=missing, unknown_targets=extra, unknown_robots=unknown)
        if self.env is None or missing or extra or unknown:
            return dict(status='invalid_assignment', satisfied=False, revision=self.loaded_revision,
                **errors, targets=[dict(target_id=i, robot_id=assignments.get(i), satisfied=False,
                    status='unassigned' if i in missing else 'not_checked') for i in ids])
        diagnostics = []
        rows = []
        for target_id in ids:
            try:
                rid = assignments[target_id]
                attempts = []
                for ee in self.env.robots[rid].gripper_controls:
                    attempt = self.reachability.validate_reachability(robot_id=rid, target_id=target_id,
                        end_effector_id=ee)
                    attempts.append(attempt)
                    if attempt['status'] == 'reachable':
                        break
                if not attempts:
                    raise ValueError('Robot has no calibrated end effector')
                row = attempts[-1]
                row['end_effector_attempts'] = [dict(end_effector_id=a.get('end_effector_id'), status=a['status']) for a in attempts]
                row.update(target_id=target_id, satisfied=row['status'] == 'reachable')
            except Exception as exc:
                diagnostics.append(dict(target_id=target_id, robot_id=assignments[target_id], error=str(exc)))
                row = dict(target_id=target_id, robot_id=assignments[target_id], satisfied=False,
                           status='error', error=f'{type(exc).__name__}: {exc}')
            rows.append(row)
        satisfied = all(row['satisfied'] for row in rows)
        result = dict(status='satisfied' if satisfied else 'unsatisfied', satisfied=satisfied,
                      module_count=self.module_count,
                      revision=self.loaded_revision, targets=rows, backend_diagnostics=diagnostics,
                      scope='Independent collision-aware endpoint IK; not dynamic task success')
        (self.output / 'validation.json').write_text(json.dumps(result, indent=2))
        self.validation_result = result
        return result

    def finish(self):
        """Finalize the current validated design when optimization is complete."""
        result = self.validation_result
        if (not self.valid or result is None or not result['satisfied']
                or result['revision'] != self.loaded_revision):
            return dict(status='not_ready', finished=False, revision=self.loaded_revision,
                        error='Submit a design with all targets satisfied before calling finish.')
        result = dict(result, status='finished', finished=True)
        (self.output / 'result.json').write_text(json.dumps(result, indent=2))
        self.finished = True
        return result

    def close(self):
        if self.env is not None:
            self.env.close()
