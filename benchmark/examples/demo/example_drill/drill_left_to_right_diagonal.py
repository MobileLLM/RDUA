"""Collision-checked drilling with gravity compensation and native backing contact."""
from itertools import product
import numpy as np
import mujoco
from byorobotsim.controller import MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from byorobotsim.controller.commands import Feedback

class DrillingController(MotionController):
    TASK_ID = 'drill_left_to_right_diagonal'
    planning_backend = 'mujoco'

    def __init__(self, context):
        super().__init__(context, MujocoPlanner(context))
        self.joints=tuple(j for spec in context['actions'].values() for j in spec['ids'])
        self.planner.configure(self.joints,'drill__tool0')
        self.feedback=Feedback(gravity=True,velocity_feedforward=True,integral_gain=.8,integral_limit=.06)
        sync=self.planner.sync
        def observe(obs):
            self.obs=obs
            sync(obs)
        self.planner.sync=observe
        self.planner.allowed_contacts.add(frozenset(('robot/drill__rod','workspace/body/drill_backstop')))
        z=context['planning']['zero_link_positions']
        self.L1=z['j3__root'][2]-z['j2__root'][2]
        self.L2=z['j4__root'][2]-z['j3__root'][2]
        self.offset=z['j5__root'][0]-z['j2__root'][0]
        self.reach=z['drill__tool0'][2]-z['j6__root'][2]
        self.wrist=z['j6__root'][1]-z['j5__root'][1]

    def ik(self,position,branch,reference):
        yaw,elbow,orientation,spin=branch
        origin=self.planner.measured.xpos[self.planner.model.body('robot/j2__root').id]
        x,y=position[:2]-origin[:2]-[0,self.reach]
        radius=np.hypot(x,y)
        if radius<abs(self.offset): return None
        q1=np.arctan2(y,x)+yaw*np.arccos(self.offset/radius)
        yy=-np.sin(q1)*x+np.cos(q1)*y
        zz=position[2]+orientation*self.wrist-origin[2]
        cosine=(yy*yy+zz*zz-self.L1**2-self.L2**2)/(2*self.L1*self.L2)
        if abs(cosine)>1: return None
        q3=elbow*np.arccos(cosine)
        q2=np.arctan2(-yy,zz)-np.arctan2(self.L2*np.sin(q3),self.L1+self.L2*np.cos(q3))
        q4=q2+q3+orientation*np.pi/2
        q5=q1 if orientation==1 else np.pi-q1
        raw=np.array([q1,q2,q3,q4,q5,spin])
        ref=np.array([reference[j] for j in self.joints])
        values=ref+(raw-ref+np.pi)%(2*np.pi)-np.pi
        values[2]=q3
        if np.any(values<self.planner.lower) or np.any(values>self.planner.upper):return None
        return dict(zip(self.joints,map(float,values)))

    def clear_edge(self,first,second):
        a=np.array([first[j] for j in self.joints]);b=np.array([second[j] for j in self.joints])
        count=max(2,int(np.ceil(np.max(np.abs(b-a))/.025))+1)
        return all(self.planner.collision_free(a+t*(b-a)) for t in np.linspace(0,1,count))

    def choose_stroke(self,mouth):
        options=[]
        for branch in (axes+(spin,) for axes in product((-1,1),repeat=3) for spin in (np.pi,np.pi/2,-np.pi/2,0.0)):
            q=self.targets.copy()
            for depth in np.linspace(.051,-.12,40):
                q=self.ik(mouth+np.array([0,depth,0]),branch,q)
                if q is None or not self.planner.is_collision_free(q):break
            else:
                direct=self.clear_edge(self.targets,q)
                delta=np.array([q[j]-self.targets[j] for j in self.joints])
                options.append((not direct,np.linalg.norm(delta),branch,q))
        if not options:raise RuntimeError('No collision-free insertion stroke')
        options.sort(key=lambda option:option[:2])
        for indirect,score,branch,q in options:
            try:
                path=self.planner.plan_joints(q) if indirect else [q]
            except RuntimeError:continue
            # Remove unnecessary search waypoints while preserving checked edges.
            pruned=[];start=self.targets.copy();index=0
            while index<len(path):
                end=len(path)-1
                while end>index and not self.clear_edge(start,path[end]):end-=1
                pruned.append(path[end]);start=path[end];index=end+1
            return branch,pruned
        raise RuntimeError('No clear route to drilling pose')

    def straight(self,position,branch,seconds):
        start,_=self.planner.forward_kinematics(self.targets)
        for t in np.linspace(0,1,self._steps(seconds)):
            smooth=t*t*(3-2*t)
            q=self.ik(start+smooth*(position-start),branch,self.targets)
            if q is None or not self.planner.is_collision_free(q):
                raise RuntimeError('Drilling stroke lost clearance')
            yield self.track(q)

    def program(self):
        yield self.hold(.2)
        frames=np.asarray(self.obs['privileged_obs']['hole_frame']).copy()
        for frame in frames:
            mouth=np.asarray(frame[:3],float)
            # Keep all changing target state observation supplied.
            rotation=np.empty(9);mujoco.mju_quat2Mat(rotation,np.asarray(frame[3:],float))
            normal=rotation.reshape(3,3)[:,2]
            if np.linalg.norm(normal-np.array([0,1,0]))>1e-4:
                raise RuntimeError('Unexpected drilling panel orientation')
            branch,path=self.choose_stroke(mouth)
            for q in path:
                distance=max(abs(q[j]-self.targets[j]) for j in self.joints)
                yield self.move_joints(q,seconds=max(.45,distance/1.0))
            yield self.hold(.35)
            yield from self.straight(mouth-.008*normal,branch,.75)
            yield self.hold(.2)
            yield from self.straight(mouth+.051*normal,branch,1.1)
            yield self.hold(.45)
            yield from self.straight(mouth-.008*normal,branch,1.15)
            yield from self.straight(mouth-.12*normal,branch,.65)
            yield self.hold(.2)
