"""Plan rack access and use live control poses to limit physical contact travel."""

import math
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from byorobotsim.controller import MotionController
from byorobotsim.controller.commands import Feedback
from byorobotsim.controller.backends.mujoco import MujocoPlanner

class RackController(MotionController):
    TASK_ID = 'open_right_yellow_close'
    planning_backend = 'mujoco'
    requires_privileged_obs = True

    def __init__(self, context):
        super().__init__(context, MujocoPlanner(context), feedback=Feedback(gravity=True))
        self.arm = tuple((j for spec in context['actions'].values() for j in spec['joint_target_ranges']))
        self.planner.configure(self.arm, 'hand__tool0')
        self.left = 'left' in self.TASK_ID
        self.rack = 'left_rack' if self.left else 'right_rack'
        self.prefix = 'workspace/object/' + self.rack + '/'
        self.planner.bind_state(self.prefix + 'door_hinge', 'door_joint_state')
        sync = self.planner.sync

        def observe(obs):
            self.obs = obs['privileged_obs']
            sync(obs)
        self.planner.sync = observe
        self.rng = np.random.default_rng(context['episode_seed'])
        self.q = Rotation.from_euler('x', -90, degrees=True).as_quat(scalar_first=True)
        self.phase = 'init'

    def pose(self, pos, quat=None, contact=False, attempts=16):
        # Search bounded IK branches; transit goals must pass scene collision checks.
        p = self.planner
        pos = np.asarray(pos, float)
        quat = self.q if quat is None else quat
        rot = Rotation.from_quat(quat, scalar_first=True)
        ref = np.array([self.targets[j] for j in self.arm])
        best = None
        p.scratch.qpos[:] = p.measured.qpos

        def residual(x):
            p.scratch.qpos[p.addresses] = x
            mujoco.mj_kinematics(p.model, p.scratch)
            actual = Rotation.from_matrix(p.scratch.xmat[p.tip_id].reshape(3, 3))
            return np.r_[p.scratch.xpos[p.tip_id] - pos, 0.25 * (rot * actual.inv()).as_rotvec(), 5e-05 * (x - ref)]
        seeds = [ref, np.array([0, 0.3, -2, 0, 1, 0]), np.array([0, -2, -2, 0, 3, 0])]
        seeds += [ref + self.rng.uniform(-3, 3, len(ref)) for _ in range(attempts)]
        for seed in seeds:
            fit = p.solve_ik(residual, np.clip(seed, p.lower + 0.01, p.upper - 0.01), bounds=(p.lower, p.upper), max_nfev=90)
            if np.linalg.norm(fit.fun[:6]) > 0.0015:
                continue
            x = fit.x
            x = ref + (x - ref + np.pi) % (2 * np.pi) - np.pi
            clear = p.collision_free(x)
            if not clear and (not contact):
                continue
            cost = np.linalg.norm(x - ref)
            if best is None or cost < best[0]:
                best = (cost, x.copy())
            if best and (best[0] < 0.8 or len(seeds) == 1):
                break
        if best is None:
            raise RuntimeError('No reachable safe pose ' + str(pos))
        return dict(zip(self.arm, best[1]))

    def go(self, pos, quat=None, seconds=2, contact=False, planned=False):
        goals = self.pose(pos, quat, contact=contact)
        yield self.move_joints(goals, seconds=seconds, planned=planned)
        yield self.hold(0.25)

    def door_pose(self, angle, depth=0.03):
        # Authored hinge and handle geometry; the live hinge angle comes from observations.
        sg = -1 if self.left else 1
        r = Rotation.from_rotvec([0, 0, sg * angle])
        hinge = np.array([-0.834 if self.left else 0.834, -0.435, 0.93])
        local = np.array([0.563 if self.left else -0.563, -0.057, 0])
        return (hinge + r.apply(local) + np.array([0, depth, 0]), self.q)

    def door_move(self, opening):
        self.phase = 'open_door' if opening else 'close_door'
        angle = float(self.obs['door_joint_state'][0])
        pos, quat = self.door_pose(angle, -0.14 if opening else -0.04)
        yield self.open('hand', seconds=0.4)
        yield from self.go(pos, quat, seconds=3, planned=True)
        pos, quat = self.door_pose(float(self.obs['door_joint_state'][0]), 0.03)
        yield from self.go(pos, quat, seconds=2, contact=True)
        yield self.close('hand', seconds=1)
        angle = float(self.obs['door_joint_state'][0])
        # Open beyond the evaluator threshold to clear the low control panel.
        target = 1.53 if opening else 0.005
        for a in np.linspace(angle, target, 85):
            pos, quat = self.door_pose(float(a), 0.03)
            yield self.move_joints(self.pose(pos, quat, contact=True, attempts=0), seconds=0.09)
        yield self.hold(0.4)
        yield self.open('hand', seconds=0.5)
        angle = float(self.obs['door_joint_state'][0])
        pos, quat = self.door_pose(angle, -0.1)
        yield from self.go(pos, quat, seconds=1.5, contact=True)
        if opening:
            yield from self.go([-0.35 if self.left else 0.35, -1.12, 0.7], seconds=3, planned=True)

    def program(self):
        yield from self.door_move(True)
        yield self.close('hand', seconds=0.6)
        self.phase = 'buttons'
        button_q = (Rotation.from_quat(self.q, scalar_first=True) * Rotation.from_euler('z', 90, degrees=True)).as_quat(scalar_first=True)
        for key in ['green_button_pose', 'yellow_button_pose']:
            if key not in self.obs:
                continue
            a = np.array(self.obs[key][:3], float)
            yield from self.go(a + [0, -0.2, 0], button_q, seconds=3, planned=True)
            yield from self.go(a + [0, -0.012, 0], button_q, seconds=2, contact=True)
            # Stop from measured button travel before reaching its physical limit.
            for y in np.linspace(-0.012, 0.012, 240):
                if float(self.obs[key][1]) - a[1] > 0.0048:
                    break
                yield self.track(self.pose(a + [0, float(y), 0], button_q, contact=True, attempts=0))
            yield from self.go(a + [0, -0.03, 0], button_q, seconds=0.3, contact=True)
            yield from self.go(a + [0, -0.2, 0], button_q, seconds=1.5, contact=True)
        if 'red_switch_pose' in self.obs:
            self.phase = 'switch'
            a = np.array(self.obs['red_switch_pose'][:3], float)
            q = (Rotation.from_quat(self.q, scalar_first=True) * Rotation.from_euler('z', 270 if self.left else 90, degrees=True)).as_quat(scalar_first=True)
            yield self.open('hand', seconds=0.5)
            yield from self.go(a + [0, -0.2, 0.025], q, seconds=3, planned=True)
            yield from self.go(a + [0, -0.04, 0.025], q, seconds=2, contact=True)
            # The two contact postures need different withdrawal thresholds.
            y = -0.04
            for _ in range(600):
                angle = Rotation.from_quat(self.obs['red_switch_pose'][3:], scalar_first=True).as_rotvec()[0]
                if angle > (0.25 if self.left else 0.235):
                    break
                y = min(-0.004, y + ((3e-05 if angle > 0.15 else 0.00012) if self.left else 9e-05))
                yield self.track(self.pose(a + [0, y, 0.025], q, contact=True, attempts=0))
            yield self.track(self.pose(a + [0, -0.06, 0.025], q, contact=True, attempts=0))
            yield self.hold(0.4)
            yield from self.go(a + [0, -0.2, 0.025], q, seconds=2, contact=True)
        yield from self.go([-0.35 if self.left else 0.35, -1.12, 0.7], seconds=3, planned=True)
        yield from self.door_move(False)
        self.phase = 'finished'
        yield self.hold(1)
