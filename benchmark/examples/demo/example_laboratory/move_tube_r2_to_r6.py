import numpy as np
from byorobotsim.controller import MotionController, Feedback
from byorobotsim.controller.backends.mujoco import MujocoPlanner

class TransferController(MotionController):
    TASK_ID = 'move_tube_r2_to_r6'
    planning_backend = 'mujoco'
    def __init__(self, context):
        super().__init__(context, MujocoPlanner(context))
        self.feedback = Feedback(gravity=True, velocity_feedforward=True, integral_gain=.5, integral_limit=.08)
        joints=tuple(j for spec in context['actions'].values() for j in spec['joint_target_ranges'])
        self.planner.configure(joints, 'hand__tool0')
        self.object_joint='workspace/object/sample_tube/free'
        self.planner.bind_state(self.object_joint,'object_pose',free_body=True)
        self.object_adr=int(self.planner.model.joint(self.object_joint).qposadr[0])
        for finger in ['hand__link7','hand__link8']:
            self.planner.allowed_contacts.add(frozenset(['robot/'+finger,'workspace/object/sample_tube/object']))
        self.stage='init'
    def obj(self):
        return self.planner.measured.qpos[self.object_adr:self.object_adr+3].copy()
    def program(self):
        q=np.array([0.,1.,0.,0.])
        yield self.hold(.3)
        src=self.obj();grasp=src+np.array([0,0,.080]);pre=grasp+np.array([0,0,.10])
        self.stage='approach'
        yield self.move_to(pre,q,seconds=2,motion='linear')
        yield self.move_to(grasp,q,seconds=2,motion='linear')
        yield self.hold(.4)
        self.stage='grip'
        yield self.close('hand',seconds=1.2)
        self.stage='lift'
        yield self.move_to(grasp+np.array([0,0,.15]),q,seconds=2,motion='linear')
        yield self.hold(.5)
        target=np.array([.5666666667,-.19,.909])
        tip,_=self.planner.forward_kinematics(self.planner.joint_positions())
        offset=tip-self.obj()
        dst=target+offset
        self.stage='transfer'
        yield self.move_to(dst+np.array([0,0,.15]),q,seconds=2,motion='linear')
        self.stage='place'
        yield self.move_to(dst,q,seconds=3,motion='linear')
        yield self.hold(.5)
        self.stage='release'
        yield self.open('hand',seconds=1)
        yield self.move_to(dst+np.array([0,0,.12]),q,seconds=2,motion='linear')
        self.stage='done'
        yield self.hold(3)
