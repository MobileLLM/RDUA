"""Observation-driven cube transfer with collision-checked MuJoCo planning."""
import numpy as np
from scipy.spatial.transform import Rotation
from byorobotsim.controller import MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from byorobotsim.controller.commands import Feedback

class TransferController(MotionController):
    TASK_ID = 'move_box_left_to_right'
    planning_backend = 'mujoco'
    requires_privileged_obs = True

    def __init__(self, context):
        super().__init__(context, MujocoPlanner(context))
        arm = tuple((j for spec in context['actions'].values() for j in spec['joint_target_ranges']))
        self.planner.configure(arm, 'gripper__tool0')
        self.planner.bind_state('workspace/object/box/free', 'box_frame', free_body=True)
        self.feedback = Feedback(gravity=True, velocity_feedforward=True, integral_gain=0.15, integral_limit=0.06)
        for finger in ('gripper__link7', 'gripper__link8'):
            self.planner.allowed_contacts.add(frozenset(('robot/' + finger, 'workspace/object/box/object')))

    def box_position(self):
        a = int(self.planner.model.joint('workspace/object/box/free').qposadr[0])
        return self.planner.measured.qpos[a:a + 3].copy()

    def carry_pose(self, center, angle):
        center = np.asarray(center, dtype=float)
        phi = np.arctan2(center[1], center[0]) - np.arcsin(0.107 / np.linalg.norm(center[:2]))
        rot = Rotation.from_euler('z', phi) * Rotation.from_euler('y', np.pi - angle) * Rotation.from_euler('z', self.grasp_roll)
        z = rot.as_matrix()[:, 2]
        return (center + 0.024 * z, rot.as_quat(scalar_first=True))

    def carry(self, start, end, angle_start, angle_end, seconds):
        for f in np.linspace(0.0, 1.0, self._steps(seconds)):
            f = f * f * (3.0 - 2.0 * f)
            center = np.asarray(start) * (1.0 - f) + np.asarray(end) * f
            angle = angle_start * (1.0 - f) + angle_end * f
            pos, q = self.carry_pose(center, angle)
            targets = self.planner.inverse_kinematics(pos, q)
            if not self.planner.is_collision_free(targets):
                contacts = []
                for contact in self.planner.scratch.contact:
                    if contact.dist < -2e-05:
                        contacts.append((self.planner.model.body(self.planner.model.geom_bodyid[contact.geom[0]]).name, self.planner.model.body(self.planner.model.geom_bodyid[contact.geom[1]]).name, contact.dist))
                raise RuntimeError('Carry collision ' + str(contacts))
            yield self.track(targets)

    def program(self):
        box = self.box_position()
        alpha = np.pi / 2 if 'machine_to_' in self.TASK_ID else 0.0
        phi = np.arctan2(box[1], box[0]) - np.arcsin(0.107 / np.linalg.norm(box[:2]))
        self.grasp_roll = (phi + np.pi - alpha + np.pi) % (2 * np.pi) - np.pi
        center = box + [0.0, 0.0, 0.03]
        tip, q = self.carry_pose(center, 0.0)
        above = tip + [0.0, 0.0, 0.13]
        if '_to_left' in self.TASK_ID:
            target = np.array([-0.75, 0.05, 1.275])
        elif '_to_right' in self.TASK_ID:
            target = np.array([0.75, 0.05, 1.275])
        else:
            target = np.array([0.0, 0.685, 0.85])
        yield self.open(seconds=0.1)
        yield self.move_to(above, q, seconds=2.5)
        yield self.hold(0.3)
        box = self.box_position()
        center = box + [0.0, 0.0, 0.03]
        tip, q = self.carry_pose(center, 0.0)
        yield self.move_to(tip, q, seconds=1.4, motion='linear')
        yield self.hold(0.3)
        yield self.close(seconds=1.0)
        tilted = center + [0.0, 0.0, 0.055]
        angle = np.deg2rad(65.0)
        yield from self.carry(center, tilted, 0.0, angle, 2.6)
        lifted = tilted + [0.0, 0.0, 0.08]
        yield from self.carry(tilted, lifted, angle, angle, 1.4)
        tilted = lifted
        yield self.hold(0.3)
        last = tilted
        if 'machine_to_' in self.TASK_ID:
            front = np.array([0.0, 0.43, 1.44])
            yield from self.carry(last, front, angle, angle, 2.2)
            last = front
        if '_to_machine' in self.TASK_ID:
            arc_goal = np.array([0.0, 0.43, 1.44])
        else:
            arc_goal = target + [0.0, 0.0, 0.165]
        a0 = np.arctan2(last[1], last[0])
        a1 = np.arctan2(arc_goal[1], arc_goal[0])
        if self.TASK_ID == 'move_box_left_to_right':
            a1 += 2 * np.pi
        r0 = np.linalg.norm(last[:2])
        r1 = np.linalg.norm(arc_goal[:2])
        start_z = last[2]
        for f in np.linspace(0.0, 1.0, 13)[1:]:
            a = a0 + (a1 - a0) * f
            r = r0 + (r1 - r0) * f
            next_center = np.array([r * np.cos(a), r * np.sin(a), start_z + (arc_goal[2] - start_z) * f])
            yield from self.carry(last, next_center, angle, angle, 0.5)
            last = next_center
        if '_to_machine' in self.TASK_ID:
            low = np.array([0.0, 0.685, 1.02])
            yield from self.carry(last, low, angle, angle, 1.8)
            last = low
        yield self.hold(0.3)
        upright = target + [0.0, 0.0, 0.1]
        yield from self.carry(last, upright, angle, 0.0, 1.2)
        placed = target + [0.0, 0.0, 0.031]
        yield from self.carry(upright, placed, 0.0, 0.0, 1.0)
        yield self.hold(0.3)
        yield self.open(seconds=0.8)
        yield from self.carry(placed, placed + [0.0, 0.0, 0.13], 0.0, 0.0, 1.0)
        yield self.hold(1.0)
