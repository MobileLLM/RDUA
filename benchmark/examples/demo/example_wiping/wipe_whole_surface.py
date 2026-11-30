"""Raster the observed surface cells and revisit any remaining goals."""
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from byorobotsim.controller import Feedback, MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner as BasePlanner

class MujocoPlanner(BasePlanner):
    """Private planner that tracks observations, permits pad contact, and leaves pad clocking free."""

    def sync(self, obs):
        """Synchronize measured joints and retain the current task observation."""
        self.observation = obs
        super().sync(obs)

    def inverse_kinematics(self, position, quaternion=None):
        """Fit pad position and normal while penalizing forbidden contacts and posture changes."""
        if quaternion is None:
            return super().inverse_kinematics(position)
        normal = Rotation.from_quat(quaternion, scalar_first=True).apply([0, 0, 1])
        reference = getattr(self, 'reference', self.measured.qpos[self.addresses]).copy()
        self.scratch.qpos[:] = self.measured.qpos

        def residual(q):
            self.scratch.qpos[self.addresses] = q
            mujoco.mj_fwdPosition(self.model, self.scratch)
            n = self.scratch.xmat[self.tip_id].reshape(3, 3)[:, 2]
            penalty = np.zeros(self.model.nbody)
            for c in self.scratch.contact:
                bodies = [int(self.model.geom_bodyid[g]) for g in c.geom]
                if not self.robot_bodies.intersection(bodies):
                    continue
                names = frozenset((self.model.body(b).name for b in bodies))
                if names in self.allowed_contacts:
                    continue
                for b in bodies:
                    if b in self.robot_bodies:
                        penalty[b] = max(penalty[b], max(0.0, -c.dist + 0.0005))
            return np.r_[self.scratch.xpos[self.tip_id] - position, 0.3 * (n - normal), 0.001 * (q - reference), 2.0 * penalty]
        rng = getattr(self, 'rng', None)
        if rng is None:
            self.rng = np.random.default_rng(int(self.context.get('episode_seed', 0)))
            rng = self.rng
        fit = None
        for attempt in range(12):
            seed = reference if attempt == 0 else reference + rng.normal(0, 0.5 if attempt < 6 else 1.1, len(reference))
            candidate = self.solve_ik(residual, np.clip(seed, self.lower + 1e-05, self.upper - 1e-05), bounds=(self.lower, self.upper), max_nfev=160)
            if fit is None or np.linalg.norm(candidate.fun) < np.linalg.norm(fit.fun):
                fit = candidate
            if np.linalg.norm(candidate.fun[:6]) < 0.0003 and np.max(candidate.fun[6 + len(reference):]) < 0.0001:
                fit = candidate
                break
        if np.linalg.norm(fit.fun[:6]) > 0.0015:
            raise RuntimeError('Unreachable pad position/normal')
        self.reference = fit.x.copy()
        return dict(zip(self.joint_names, map(float, fit.x)))

class WipeController(MotionController):
    """Raster the observed surface cells and revisit any remaining goals."""
    TASK_ID = 'wipe_whole_surface'
    planning_backend = 'mujoco'

    def __init__(self, context):
        super().__init__(context, MujocoPlanner(context))
        ids = tuple((j for spec in context['actions'].values() for j in spec['ids'] if j in spec['joint_target_ranges']))
        self.planner.configure(ids, 'pad__tool0')
        self.planner.allowed_contacts.add(frozenset(['robot/pad__pad', 'workspace/body/slanted_surface']))
        self.feedback = Feedback(gravity=True, velocity_feedforward=True)

    def frames(self):
        """Read the remaining legal goals from the latest observation."""
        return np.asarray(self.planner.observation['privileged_obs'].get('spot_frame', [])).reshape(-1, 7)

    def slide(self, pos, seconds):
        """Yield a continuous Cartesian segment, solving only against the private planning model."""
        start, _ = self.planner.forward_kinematics(self.targets)
        if self.TASK_ID == 'wipe_upper_half' and hasattr(self, 'ux'):
            local = start - self.origin
            if np.dot(local, self.ux) < 0.05 and np.dot(local, self.normal) < 0.012:
                start = start + self.boundary_integral * self.ux
        count = max(1, int(np.ceil(seconds / self.dt)))
        for k in range(count):
            f = (k + 1) / count
            pt = start + (pos - start) * f
            if self.TASK_ID == 'wipe_upper_half' and hasattr(self, 'ux'):
                local = pt - self.origin
                if np.dot(pos - self.origin, self.ux) < 0.05 and np.dot(local, self.ux) < 0.05 and (np.dot(local, self.normal) < 0.012):
                    actual, _ = self.planner.forward_kinematics(self.planner.joint_positions())
                    if np.dot(actual - self.origin, self.normal) < 0.017:
                        error = np.dot(actual - self.origin, self.ux) - 0.042
                        self.boundary_integral = np.clip(self.boundary_integral + 4 * self.dt * error, -0.001, 0.006)
                    pt = pt - self.boundary_integral * self.ux
            q = self.planner.inverse_kinematics(pt, self.quat)
            yield self.track(q)

    def program(self):
        """Generate motion lazily so every goal decision uses the latest observation."""
        frames = self.frames()
        if not len(frames):
            return
        rot = Rotation.from_quat(frames[0, 3:], scalar_first=True)
        self.normal = rot.apply([0, 0, 1])
        self.quat = (rot * Rotation.from_euler('x', np.pi)).as_quat(scalar_first=True)
        ux = rot.apply([1, 0, 0])
        uy = rot.apply([0, 1, 0])
        self.ux = ux
        self.origin = np.array([0.53, 0, 1.042340508])
        self.boundary_integral = 0.0
        pts = frames[:, :3].astype(float)
        if self.TASK_ID == 'wipe_upper_half':
            origin = np.array([0.53, 0, 1.042340508])
            local = (pts - origin) @ ux
            pts += np.maximum(0.0, 0.042 - local)[:, None] * ux
            y = pts @ uy
            pts += np.where(local < 0.04, 0.0, np.clip(y, -0.359, 0.359) - y)[:, None] * uy
        xs = np.round(pts @ ux, 4)
        ys = pts @ uy
        rows = []
        for i, x in enumerate(np.unique(xs)):
            row = np.where(xs == x)[0]
            row = row[np.argsort(ys[row])]
            if i % 2 == 0:
                row = row[::-1]
            rows.append(pts[row])
        first = rows[0][0]
        yield from self.slide(first + 0.1 * self.normal, 1.6)
        yield from self.slide(first - 0.003 * self.normal, 0.7)
        yield from self.slide(first - 0.003 * self.normal, 0.4)
        previous = first
        for i, row in enumerate(rows):
            if i:
                yield from self.slide(row[0] - 0.003 * self.normal, 0.28)
                yield self.hold(0.08)
            speed = 0.2 if self.TASK_ID == 'wipe_upper_half' and i == 0 else 0.28
            yield from self.slide(row[-1] - 0.003 * self.normal, np.linalg.norm(row[-1] - row[0]) / speed)
            if not (self.TASK_ID == 'wipe_upper_half' and i == 0):
                yield from self.slide(row[-1] - 0.003 * self.normal, 0.14)
        for i in range(50):
            frames = self.frames()
            if not len(frames):
                return
            actual, _ = self.planner.forward_kinematics(self.targets)
            pt = frames[np.argmin(np.linalg.norm(frames[:, :3] - actual, axis=1)), :3].astype(float)
            if self.TASK_ID == 'wipe_upper_half':
                pt += max(0.0, 0.042 - np.dot(pt - origin, ux)) * ux
                if np.dot(pt - origin, ux) > 0.05:
                    pt += (np.clip(pt @ uy, -0.359, 0.359) - pt @ uy) * uy
            yield from self.slide(pt - 0.004 * self.normal, max(0.22, np.linalg.norm(pt - actual) / 0.24))
            yield self.hold(0.18)
