"""Replay saved geometric witnesses against the current throw-bottle mount configs.

Run: uv run python -m evaluation.tools.validate_mounts --styles style01 style02 style03 style04
This checks reach and sampled paths; it does not certify grasp retention or task success.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim import SimulationConfig, RobotGymnasiumConfig

ROOT = Path(__file__).resolve().parents[2]
HARDWARE = ROOT / 'evaluation/configs/robot_config/workstation_desk'
WITNESS = HARDWARE.parent / 'throw_bottle_mount_validation.json'
PENETRATION_TOLERANCE_M = 0.0002
JOINT_SAMPLE_STEP_RAD = 0.025


class MountValidator:
    """Check a saved joint path against the composed native MuJoCo scene."""

    def __init__(self, layout, robot, style='style01'):
        cls = next(c for c in TASK_REGISTRY['workstation_assistant'] if c.TASK_ID == 'throw_cyan_cube_to_trash')
        self.robot_path = HARDWARE / f'L{layout:02}_robot_{robot}.yaml'
        self.mount_path = HARDWARE / f'L{layout:02}_mount_{robot}.yaml'
        self.document = yaml.safe_load(self.robot_path.read_text())
        self.env = cls(robot_path=self.robot_path, mount_path=self.mount_path,
                       workspace_layout=f'layout{layout:02}', workspace_style=style,
                       sim_config=SimulationConfig(headless=True, timestep=0.00025),
                       gym_config=RobotGymnasiumConfig(enable_visual=False))
        self.env.reset(seed=0)
        self.m, self.d = self.env.runtime.model, self.env.runtime.data
        self.names = self.document['arm_joints_name'][0]
        joint_ids = [self.m.joint('robot/' + name).id for name in self.names]
        self.qadr = self.m.jnt_qposadr[joint_ids]
        self.bounds = self.m.jnt_range[joint_ids].T.copy()
        self.home = self.d.qpos[self.qadr].copy()
        self.tool = self.m.body('robot/' + self.document['manipulation']['tool_link']).id
        self.offset = np.array(self.document['manipulation']['grasp_contact_center'])
        self.offset += self.document['manipulation']['tool_from_grasp']['position']
        self.root = next(i for i in range(1, self.m.nbody) if self.m.body(i).name.startswith('robot/'))
        self.robot_bodies = {i for i in range(self.m.nbody) if self.m.body(i).name.startswith('robot/')}
        self.bottle_body = self.env.runtime.workspace_object_ids['bottle']
        self.bottle_adr = self.m.jnt_qposadr[self.m.body_jntadr[self.bottle_body]]
        self.bottle_reset = self.d.qpos[self.bottle_adr:self.bottle_adr+7].copy()
        self.bottle = self.bottle_reset[:3].copy()
        self.payload_local = np.array([0.0, 0.0, 0.04])
        self.payload_rotation = Rotation.from_euler('x', np.pi).as_matrix()
        fingers = {'panda_leftfinger', 'panda_rightfinger', 'link7', 'link8'}
        self.gripper_bodies = {i for i in self.robot_bodies
                               if self.m.body(i).name.rsplit('/', 1)[-1] in fingers}
        collision_geoms = [i for i in range(self.m.ngeom) if self.m.geom_contype[i] or self.m.geom_conaffinity[i]]
        self.base_geoms = [i for i in collision_geoms if self.m.geom_bodyid[i] in self.robot_bodies
                           and self.m.body_weldid[self.m.geom_bodyid[i]] == self.root]
        self.world_geoms = [i for i in collision_geoms if self.m.geom_bodyid[i] not in self.robot_bodies]
        self.finger_targets = {False: {}, True: {}}
        self.workspace_clearance_m = 0.0
        self.penetration_tolerance_m = PENETRATION_TOLERANCE_M
        for control in self.env.robot.gripper_controls.values():
            for closed, targets in ((False, control.open_targets), (True, control.closed_targets)):
                for name, target in targets.items():
                    address = self.m.jnt_qposadr[self.m.joint('robot/' + name).id]
                    self.finger_targets[closed][address] = target
        self.setq(self.home)

    def setq(self, q, carry=False):
        """Update kinematics with the bottle rigidly following its pickup transform."""
        self.d.qpos[self.qadr] = q
        for address, target in self.finger_targets[carry].items():
            self.d.qpos[address] = target
        self.d.qpos[self.bottle_adr:self.bottle_adr+7] = self.bottle_reset
        mujoco.mj_kinematics(self.m, self.d)
        if carry:
            rot = self.d.xmat[self.tool].reshape(3, 3)
            self.d.qpos[self.bottle_adr:self.bottle_adr + 3] = self.center() + rot @ self.payload_local
            quaternion = Rotation.from_matrix(rot @ self.payload_rotation).as_quat()[[3, 0, 1, 2]]
            self.d.qpos[self.bottle_adr + 3:self.bottle_adr + 7] = quaternion
            mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)

    def center(self):
        """Return the calibrated finger contact center in world coordinates."""
        return self.d.xpos[self.tool] + self.d.xmat[self.tool].reshape(3, 3) @ self.offset

    def collisions(self, q, carry=False):
        """Check native self contacts, fixtures, and the carried bottle geometry."""
        self.setq(q, carry)
        margins, gaps = self.m.geom_margin.copy(), self.m.geom_gap.copy()
        if self.workspace_clearance_m:
            # Inactive near contacts expose clearance without changing native geometry.
            robot_geoms = np.isin(self.m.geom_bodyid, list(self.robot_bodies))
            self.m.geom_margin[robot_geoms] = self.workspace_clearance_m + 0.001
            self.m.geom_gap[robot_geoms] = self.workspace_clearance_m + 0.001
        try:
            mujoco.mj_collision(self.m, self.d)
        finally:
            self.m.geom_margin[:] = margins
            self.m.geom_gap[:] = gaps
        result = []
        for c in self.d.contact:
            a, b = [int(self.m.geom_bodyid[g]) for g in c.geom]
            if a in self.robot_bodies or b in self.robot_bodies:
                other = b if a in self.robot_bodies else a
                arm = a if a in self.robot_bodies else b
                if other == self.bottle_body and arm in self.gripper_bodies:
                    continue
                workspace_pair = (a in self.robot_bodies) != (b in self.robot_bodies)
                threshold = (self.workspace_clearance_m if self.workspace_clearance_m
                             and workspace_pair and other != self.bottle_body
                             else -self.penetration_tolerance_m)
                if c.dist < threshold:
                    result.append((self.m.body(a).name, self.m.body(b).name, float(-c.dist)))
            elif carry and self.bottle_body in (a, b) and c.dist < -self.penetration_tolerance_m:
                result.append((self.m.body(a).name, self.m.body(b).name, float(-c.dist)))
        return result

    def base_collisions(self):
        """Explicitly check static base pairs omitted by MuJoCo's welded-body filter."""
        self.setq(self.home)
        result = []
        for a in self.base_geoms:
            for b in self.world_geoms:
                distance = mujoco.mj_geomDistance(self.m, self.d, a, b, 0.01, None)
                if distance < -self.penetration_tolerance_m:
                    result.append((self.m.geom(a).name, self.m.geom(b).name, float(-distance)))
        return result

    def validate(self, entry):
        """Independently check mount bounds, endpoints, and every saved path segment."""
        self.workspace_clearance_m = entry.get('workspace_clearance_m', 0.0)
        self.penetration_tolerance_m = entry.get('penetration_tolerance_m', PENETRATION_TOLERANCE_M)
        if [stage['stage'] for stage in entry['stages']] != ['approach', 'pickup', 'lift', 'release']:
            raise ValueError('Witness must contain approach, pickup, lift, and release in order')
        declaration = yaml.safe_load(self.mount_path.read_text())['robots']['assistant']['mounts']['base']
        if declaration != entry['mount']:
            raise ValueError('Mount declaration differs from the saved witness')
        region = self.env.workspace.regions[declaration['region']]
        footprint = np.array(self.env.robot.mount_frames['base'].size_m)
        remaining = (np.array(region.size_m) - footprint) / 2 - np.abs(declaration['position_uv_m'])
        if np.min(remaining) < 0.005 - 1e-5:
            raise ValueError('Full base footprint must fit with a 5 mm edge margin')
        if self.base_collisions() or self.collisions(self.home):
            raise ValueError('Robot collides with the workspace at reset')
        expected = self.home
        samples = 0
        errors = []
        for stage in entry['stages']:
            carry = stage['stage'] in ('lift', 'release')
            route = np.asarray(stage['path'], dtype=float)
            if route.ndim != 2 or route.shape[1] != len(self.names) or len(route) < 2:
                raise ValueError('Invalid joint path shape')
            if not np.isfinite(route).all() or np.any(route < self.bounds[0]) or np.any(route > self.bounds[1]):
                raise ValueError('Path exceeds the native joint limits')
            if not np.allclose(route[0], expected, atol=1e-6):
                raise ValueError('Discontinuous path between stages')
            for start, goal in zip(route, route[1:]):
                count = max(2, int(np.ceil(np.max(np.abs(goal-start))/JOINT_SAMPLE_STEP_RAD)) + 1)
                for q in np.linspace(start, goal, count):
                    contacts = self.collisions(q, carry)
                    if contacts:
                        raise ValueError(f"{stage['stage']} path collision: {contacts[0]}")
                    samples += 1
            self.setq(route[-1], carry)
            point = self.d.xpos[self.bottle_body] if carry else self.center()
            position_error = float(np.linalg.norm(point - stage['target_m']))
            axis = self.d.xmat[self.tool].reshape(3, 3)[:, 2]
            angle_error = float(np.arccos(np.clip(axis @ stage['approach_axis'], -1, 1)))
            if position_error >= 0.004 or angle_error >= 0.04:
                raise ValueError(f"{stage['stage']} endpoint misses position or approach orientation")
            errors.append({'stage': stage['stage'], 'position_error_m': position_error,
                           'axis_error_rad': angle_error})
            expected = route[-1]
            if stage['stage'] == 'pickup':
                rotation = self.d.xmat[self.tool].reshape(3, 3)
                self.payload_local = rotation.T @ (self.bottle - self.center())
                self.payload_rotation = rotation.T.copy()
        return {'valid': True, 'samples': samples, 'endpoints': errors,
                'workspace_clearance_m': self.workspace_clearance_m,
                'penetration_tolerance_m': self.penetration_tolerance_m,
                'world_base_position_m': self.m.body_pos[self.root].tolist()}

    def replay_physics(self, entry):
        """Drive native motors along a witness with real grasp, gravity, and release physics."""
        routes = []
        for stage in entry['stages']:
            carry = stage['stage'] in ('lift', 'release')
            route = stage['path']

            def clear_edge(start, goal):
                """Check a shortcut using the same rigid payload assumption as validation."""
                count = max(2, int(np.ceil(np.max(np.abs(np.array(goal)-start))/0.02)) + 1)
                return all(not self.collisions(q, carry) for q in np.linspace(start, goal, count))

            simplified = [route[0]]
            index = 0
            while index < len(route) - 1:
                end = len(route) - 1
                while end > index + 1 and not clear_edge(np.array(route[index]), np.array(route[end])):
                    end -= 1
                simplified.append(route[end])
                index = end
            routes.append(simplified)
        self.env.reset(seed=0)
        result = {'success': False, 'steps': 0, 'physics_steps_checked': 0,
                  'max_workspace_penetration_m': 0.0, 'workspace_penetrations': [], 'trace': []}
        stage_name = 'reset'

        def observe_contacts():
            """Inspect each solver contact set, including contacts between control intervals."""
            for contact in self.d.contact:
                a, b = [int(self.m.geom_bodyid[g]) for g in contact.geom]
                if ((a in self.robot_bodies) != (b in self.robot_bodies)
                        and self.bottle_body not in (a, b) and contact.dist < 0):
                    depth = -float(contact.dist)
                    if depth > result['max_workspace_penetration_m']:
                        result['max_workspace_penetration_m'] = depth
                        result['workspace_penetrations'] = [{
                            'bodies': [self.m.body(a).name, self.m.body(b).name],
                            'stage': stage_name, 'time_sec': float(self.d.time), 'depth_m': depth}]

        runtime = self.env.runtime
        original_control = runtime._apply_torque_control

        def checked_control():
            # The previous substep's solver contacts remain available before the next step.
            observe_contacts()
            result['physics_steps_checked'] += 1
            original_control()

        def move(q, closed, steps=1):
            """Apply normalized native joint targets without changing object state."""
            targets = dict(zip(self.names, q))
            for control in self.env.robot.gripper_controls.values():
                targets.update(control.closed_targets if closed else control.open_targets)
            info = {}
            for _ in range(steps):
                if result['steps'] >= 600:
                    raise TimeoutError('600 control steps exhausted')
                _, _, _, _, info = self.env.step(self.env.targets_to_action(targets))
                result['steps'] += 1
                observe_contacts()
            return info

        q = self.home.copy()
        runtime._apply_torque_control = checked_control
        try:
            move(q, False, 10)
            for stage, route in zip(entry['stages'], routes):
                stage_name = stage['stage']
                closed = stage['stage'] in ('lift', 'release')
                for start, end in zip(route, route[1:]):
                    count = max(2, int(np.ceil(np.max(np.abs(np.array(end)-start))/0.025)) + 1)
                    for q in np.linspace(start, end, count)[1:]:
                        move(q, closed)
                move(q, closed, 12)
                if stage['stage'] == 'pickup':
                    move(q, True, 25)
                position = list(self.env.runtime.entity_pose('bottle').position)
                result['trace'].append({'stage': stage['stage'], 'bottle_position_m': position,
                                        'joint_error_rad': float(np.max(np.abs(self.d.qpos[self.qadr]-q)))})
                if stage['stage'] == 'lift' and position[2] < self.bottle[2] + 0.06:
                    result['failure'] = 'Bottle did not remain grasped during lift'
                    return result
            stage_name = 'release_and_settle'
            info = move(q, False, 80)
            result['success'] = bool(info.get('success', False))
            result['trace'].append({'stage': 'settled',
                                    'bottle_position_m': list(self.env.runtime.entity_pose('bottle').position)})
            keys = ('success', 'failure', 'object_in_goal', 'object_supported', 'robot_contact', 'stable_duration_sec')
            result['final_info'] = {key: info[key] for key in keys if key in info}
        except TimeoutError as exc:
            result['failure'] = str(exc)
        finally:
            runtime._apply_torque_control = original_control
            result['collision_free'] = result['max_workspace_penetration_m'] == 0.0
        return result


def main(argv=None):
    """Validate recorded paths in freshly composed scenes, without model-service calls."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--witness', type=Path, default=WITNESS)
    parser.add_argument('--styles', nargs='+', choices=[f'style{i:02}' for i in range(1, 5)], default=['style01'])
    parser.add_argument('--layouts', nargs='+', choices=[f'layout{i:02}' for i in range(1, 5)])
    parser.add_argument('--robots', nargs='+', choices=['franka', 'piper'])
    parser.add_argument('--physics', action='store_true', help='Also replay native motor control; no forced object attachment')
    parser.add_argument('--output', type=Path, help='Write fresh validation results as JSON')
    args = parser.parse_args(argv)
    entries = json.loads(args.witness.read_text())['selections']
    results = []
    for entry in entries:
        if args.layouts and entry['layout'] not in args.layouts:
            continue
        if args.robots and entry['robot'] not in args.robots:
            continue
        for style in dict.fromkeys(args.styles):
            validator = None
            result = {'layout': entry['layout'], 'robot': entry['robot'], 'style': style, 'valid': False}
            try:
                validator = MountValidator(int(entry['layout'][-2:]), entry['robot'], style)
                result.update(validator.validate(entry))
                if args.physics:
                    result['physics'] = validator.replay_physics(entry)
            except (OSError, ValueError, RuntimeError) as exc:
                result['error'] = str(exc)
            finally:
                if validator is not None:
                    validator.env.close()
            results.append(result)
            print(f"{entry['layout']} {entry['robot']} {style}: {'PASS' if result['valid'] else result['error']}", flush=True)
            if 'physics' in result:
                print(f"    Physics task success: {result['physics']['success']}; "
                      f"maximum workspace penetration: {result['physics']['max_workspace_penetration_m']:.6f} m", flush=True)
    if not results:
        parser.error('No witnesses matched the requested selectors')
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(results, indent=4) + '\n')
    return int(any(not result['valid'] or (args.physics and (
                       not result.get('physics', {}).get('success')
                       or not result.get('physics', {}).get('collision_free')))
                   for result in results))


if __name__ == '__main__':
    raise SystemExit(main())
