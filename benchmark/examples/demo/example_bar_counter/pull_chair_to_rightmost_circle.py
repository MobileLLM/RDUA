import numpy as np
import mujoco
from byorobotsim.controller import MotionController
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from byorobotsim.controller.commands import Feedback

class ScenePlanner(MujocoPlanner):
    def sync(self,obs):
        super().sync(obs)
        self.obs=obs
        frames=np.asarray(obs['privileged_obs']['chair_frames'])
        if not hasattr(self,'chair_addresses'):
            slots=[int(self.model.jnt_qposadr[j]) for j in range(self.model.njnt) if self.model.jnt_type[j]==mujoco.mjtJoint.mjJNT_FREE]
            self.chair_addresses=[]
            for f in frames:
                a=min(slots,key=lambda a:np.linalg.norm(self.measured.qpos[a:a+3]-f[:3]));slots.remove(a);self.chair_addresses.append(a)
        for a,f in zip(self.chair_addresses,frames):self.measured.qpos[a:a+7]=f
        mujoco.mj_forward(self.model,self.measured)

class ChairController(MotionController):
    TASK_ID='pull_chair_to_rightmost_circle'
    planning_backend='mujoco'
    ORI=np.array([0.,0.,2**-.5,2**-.5])
    def __init__(self,context):
        super().__init__(context,ScenePlanner(context),feedback=Feedback(gravity=True,velocity_feedforward=True,integral_gain=0.,integral_limit=0.))
        self.joints=tuple(j for s in context['actions'].values() for j in s['joint_target_ranges'])
        self.planner.configure(self.joints,'hand__tool0')
        self.rng=np.random.default_rng(context['episode_seed'])
        self.load=0.
        self.geom_targets=None
    def scene(self):return self.planner.obs['privileged_obs']
    def emit(self,q,load=None):
        if load is not None:self.load=load
        p=self.planner;tool,_=p.forward_kinematics(q)
        mujoco.mj_comPos(p.model,p.scratch)
        jac=np.zeros((3,p.model.nv));rot=np.zeros_like(jac)
        point=tool+np.array([0.,-.39,.042])
        mujoco.mj_jac(p.model,p.scratch,jac,rot,point,p.model.body('robot/standoff').id)
        extra=jac[2,p.dofs]*44.145*self.load/500.
        self.geom_targets=dict(q)
        return self.track({j:q[j]+extra[i] for i,j in enumerate(self.joints)})
    def go(self,pos,seconds=2,load=None):
        start,_=self.planner.forward_kinematics(self.geom_targets or self.targets)
        initial_load=self.load
        for t in np.linspace(0,1,self._steps(seconds)):
            u=t*t*(3-2*t);p=start+(np.array(pos)-start)*u
            fraction=None if load is None else initial_load+(load-initial_load)*u
            yield self.emit(self.ik(p),fraction)
    def geometry(self):
        if hasattr(self,'kin'):return
        p=self.planner;tool,_=p.forward_kinematics(self.geom_targets)
        body=lambda n:p.scratch.xpos[p.model.body('robot/'+n).id].copy()
        a,e,b,w,s=map(body,['yaw__root','elbow__root','wrist_yaw__root','wrist_pitch__root','pitch2__root'])
        angle=self.geom_targets['wrist_pitch']
        d=(w[2]-s[2])/np.cos(angle)
        self.kin=(a,np.linalg.norm((e-a)[:2]),np.linalg.norm((b-e)[:2]),d,tool[0]-b[0],tool[1]-b[1]-d*np.sin(angle),w[2])
    def emit(self,q,load=None):
        if load is not None:self.load=load
        p=self.planner;tool,_=p.forward_kinematics(q)
        mujoco.mj_comPos(p.model,p.scratch)
        jac=np.zeros((3,p.model.nv));rot=np.zeros_like(jac)
        point=tool+np.array([0.,-.39,.042])
        mujoco.mj_jac(p.model,p.scratch,jac,rot,point,p.model.body('robot/standoff').id)
        extra=jac[2,p.dofs]*44.145*self.load/500.
        self.geom_targets=dict(q)
        return self.track({j:q[j]+extra[i] for i,j in enumerate(self.joints)})
    def go(self,pos,seconds=2,load=None):
        start,_=self.planner.forward_kinematics(self.geom_targets or self.targets)
        initial_load=self.load
        for t in np.linspace(0,1,self._steps(seconds)):
            u=t*t*(3-2*t);p=start+(np.array(pos)-start)*u
            fraction=None if load is None else initial_load+(load-initial_load)*u
            yield self.emit(self.ik(p),fraction)
    def geometry(self):
        if hasattr(self,'kin'):return
        p=self.planner;tool,_=p.forward_kinematics(self.geom_targets)
        body=lambda n:p.scratch.xpos[p.model.body('robot/'+n).id].copy()
        a,e,b,w,s=map(body,['yaw__root','elbow__root','wrist_yaw__root','wrist_pitch__root','pitch2__root'])
        angle=self.geom_targets['wrist_pitch']
        d=(w[2]-s[2])/np.cos(angle)
        self.kin=(a,np.linalg.norm((e-a)[:2]),np.linalg.norm((b-e)[:2]),d,tool[0]-b[0],tool[1]-b[1]-d*np.sin(angle),w[2])
    def ik(self,pos,clear=False,branch=None):
        self.geometry();a,l1,l2,d,c,t,z=self.kin;pos=np.asarray(pos)
        cosine=(z-pos[2])/d
        if not 0.<cosine<1.:raise RuntimeError('Vertical reach')
        pitch=np.arccos(cosine);b=pos[:2]-[c,d*np.sin(pitch)+t]
        x,y=b[0]-a[0],a[1]-b[1]
        ce=(x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
        if ce< -1.000001 or ce>1.000001:raise RuntimeError('Planar reach')
        ref=self.geom_targets or self.targets
        if branch is None:branch=np.sign((ref['elbow']+np.pi)%(2*np.pi)-np.pi) or 1.
        elbow=branch*np.arccos(np.clip(ce,-1.,1.));yaw=np.arctan2(y,x)+np.arctan2(l2*np.sin(elbow),l1+l2*np.cos(elbow))
        q=dict(yaw=yaw,elbow=elbow,wrist_yaw=-np.pi/2-yaw+elbow,wrist_pitch=pitch,pitch2=np.pi/2-pitch,wrist_roll=-np.pi/2)
        q={j:ref[j]+(q[j]-ref[j]+np.pi)%(2*np.pi)-np.pi for j in self.joints}
        if clear and not self.planner.is_collision_free(q):raise RuntimeError('Pose collision')
        return q
    def cartesian_path(self,goal):
        p=self.planner;start=p.forward_kinematics(self.geom_targets)[0]
        branch=np.sign((self.geom_targets['elbow']+np.pi)%(2*np.pi)-np.pi)
        def edge(a,b):
            for f in np.linspace(0.,1.,max(2,int(np.linalg.norm(b-a)/.025)+1)):
                try:q=self.ik(a+f*(b-a),branch=branch)
                except RuntimeError:return False
                if not p.is_collision_free(q):return False
            return True
        goal=np.array(goal)
        if edge(start,goal):return [start,goal]
        nodes=[start];parents=[-1]
        lower=np.maximum(np.minimum(start,goal)-[.55,.55,.16],[-1.65,-1.9,.28])
        upper=np.minimum(np.maximum(start,goal)+[.55,.55,.16],[1.65,.4,.70])
        for k in range(2200):
            sample=goal if k%5==0 else self.rng.uniform(lower,upper)
            near=int(np.argmin(np.linalg.norm(np.array(nodes)-sample,axis=1)))
            delta=sample-nodes[near];dist=np.linalg.norm(delta)
            candidate=nodes[near]+delta*min(1.,.14/max(dist,1e-6))
            if not edge(nodes[near],candidate):continue
            nodes.append(candidate);parents.append(near)
            if np.linalg.norm(candidate-goal)<.4 and edge(candidate,goal):
                path=[goal];i=len(nodes)-1
                while i>=0:path.append(nodes[i]);i=parents[i]
                path.reverse();short=[path[0]];idx=0
                while idx<len(path)-1:
                    for j in range(len(path)-1,idx,-1):
                        if edge(path[idx],path[j]):break
                    short.append(path[j]);idx=j
                return short
        raise RuntimeError('No Cartesian approach path')
    def free_pose(self,goal):
        path=np.array(self.cartesian_path(goal));lengths=np.linalg.norm(np.diff(path,axis=0),axis=1);arc=np.r_[0,np.cumsum(lengths)]
        cycle=self.TASK_ID in ('sort_chairs_by_height','swap_left_and_right_chairs','swap_maroon_and_navy_chairs')
        seconds=max(2.8,min(6.5 if cycle else 7.,arc[-1]/(.30 if cycle else .27)))
        for f in np.linspace(0,1,self._steps(seconds)):
            u=f*f*(3-2*f);distance=u*arc[-1];k=min(len(path)-2,max(0,int(np.searchsorted(arc,distance,side='right'))-1))
            v=(distance-arc[k])/max(lengths[k],1e-8)
            yield self.emit(self.ik(path[k]+v*(path[k+1]-path[k])),0.)
    def approach_path(self,waypoints,preferred):
        self.geometry();current=np.sign((self.geom_targets['elbow']+np.pi)%(2*np.pi)-np.pi)
        choices=[preferred,current,-current]
        for branch in choices:
            if not branch:continue
            try:
                q=self.ik(waypoints[0],branch=branch,clear=True)
                valid=True
                for a,b in zip(waypoints,waypoints[1:]):
                    for f in np.linspace(0,1,21):
                        q=self.ik(np.array(a)+f*(np.array(b)-a),branch=branch,clear=True)
                return q
            except RuntimeError:pass
        raise RuntimeError('No clear insertion')
    def flip(self,diagonal=False):
        p=self.planner;tool,_=p.forward_kinematics(self.geom_targets)
        anchor=p.scratch.xpos[p.model.body('robot/yaw__root').id].copy()
        end=p.scratch.xpos[p.model.body('robot/wrist_yaw__root').id].copy()
        elbow=p.scratch.xpos[p.model.body('robot/elbow__root').id].copy()
        length=np.linalg.norm((elbow-anchor)[:2])+np.linalg.norm((end-elbow)[:2]);delta=end-tool
        direction=np.array([2**-.5,-2**-.5]) if diagonal else np.array([0.,-1.])
        point=tool.copy();point[:2]=anchor[:2]+direction*(length-.01)-delta[:2]
        yield from self.go(point,max(1.5,np.linalg.norm(point-tool)/.30))
        q=dict(self.geom_targets);e=(q['elbow']+np.pi)%(2*np.pi)-np.pi
        q['yaw']-=e;q['elbow']-=2*e;q['wrist_yaw']-=e
        start=dict(self.geom_targets)
        for f in np.linspace(0,1,self._steps(1.)):
            u=f*f*(3-2*f)
            yield self.emit({j:start[j]+u*(q[j]-start[j]) for j in self.joints})
    def pick(self,i,preferred):
        chair=np.array(self.scene()['chair_frames'][i,:3],float);h=float(self.scene()['chair_heights'][i])
        self.held_index=i
        goal=chair.copy();goal[1]+=.39;goal[2]=h-.13
        low=goal.copy();low[2]=h-.25
        pre=low.copy();pre[1]=chair[1]+.30
        q=self.approach_path([goal,low,pre],preferred)
        current_branch=np.sign((self.geom_targets['elbow']+np.pi)%(2*np.pi)-np.pi)
        target_branch=np.sign((q['elbow']+np.pi)%(2*np.pi)-np.pi)
        if current_branch!=target_branch:
            yield from self.flip(False)
        yield from self.free_pose(pre)
        yield self.hold(.25)
        yield from self.go(low,1.2)
        yield from self.go(goal,1.)
        lift=goal.copy();lift[2]=h-(.104 if h>.72 else .09)
        yield from self.go(lift,1.2,load=1.)
        yield self.hold(.4)
    def travel(self,i,dest,buffer=False):
        tool,_=self.planner.forward_kinematics(self.geom_targets)
        chair=np.array(self.scene()['chair_frames'][i,:3]);offset=chair[:2]-tool[:2]
        if abs(dest[0]-chair[0])<.20:
            target=tool.copy();target[:2]=np.array(dest)-offset
            distance=np.linalg.norm(target-tool)
            if distance>.02:yield from self.go(target,max(1.,distance/.28))
            yield self.hold(.2)
            return
        if dest[1]<-1.05:
            waypoint=tool.copy();waypoint[:2]=np.array([np.clip(chair[0],-.30,.30),-.65])-offset
            yield from self.go(waypoint,max(1.2,np.linalg.norm(waypoint-tool)/.32))
            target=waypoint.copy();target[:2]=np.array(dest)-offset
            yield from self.go(target,max(1.2,np.linalg.norm(target-waypoint)/.32))
            yield self.hold(.3)
            return
        if abs(dest[0])<.2 and chair[1]<-1.05:
            target=tool.copy();target[:2]=np.array(dest)-offset
            yield from self.go(target,max(1.5,np.linalg.norm(target-tool)/.28))
            yield self.hold(.3)
            return
        lane=tool.copy();lane[1]=(-.63 if buffer and i!=getattr(self,'buffer_index',None) and chair[0]>.3 else -.85)-offset[1]
        if np.linalg.norm(lane-tool)>.035:yield from self.go(lane,max(1.,abs(lane[1]-tool[1])/.32))
        branch=np.sign((self.geom_targets['elbow']+np.pi)%(2*np.pi)-np.pi)
        desired=np.sign(dest[0]) if abs(dest[0])>.2 and dest[1]>-1.05 else branch
        if branch!=desired:
            yield from self.flip(buffer)
        if buffer and i!=getattr(self,'buffer_index',None):
            tool,_=self.planner.forward_kinematics(self.geom_targets)
            if tool[0]+offset[0]>.4:
                waypoint=tool.copy();waypoint[:2]=np.array([.35,-.70])-offset
                yield from self.go(waypoint,max(1.5,np.linalg.norm(waypoint-tool)/.32))
        tool,_=self.planner.forward_kinematics(self.geom_targets)
        across=tool.copy();across[:2]=np.array([dest[0],-.85])-offset
        if np.linalg.norm(across-tool)>.035:yield from self.go(across,max(1.,np.linalg.norm(across-tool)/.32))
        target=across.copy();target[:2]=np.array(dest)-offset
        if np.linalg.norm(target-across)>.035:yield from self.go(target,max(1.,np.linalg.norm(target-across)/.28))
        yield self.hold(.3)
        for _ in range(1):
            chair=np.array(self.scene()['chair_frames'][i,:3]);tool,_=self.planner.forward_kinematics(self.geom_targets)
            error=np.array(dest)-chair[:2]
            if np.linalg.norm(error)<.004:break
            tool[:2]+=np.clip(error,-.05,.05)
            yield from self.go(tool,.7)
    def put(self,i):
        h=float(self.scene()['chair_heights'][i]);tool,_=self.planner.forward_kinematics(self.geom_targets)
        tool[2]=h-.145
        yield from self.go(tool,1.2,load=0.)
        yield self.hold(.35)
        parked=float(self.scene()['chair_frames'][i,1])<-1.05
        tool[1]-=.75 if parked else .60;tool[2]=h-(.32 if parked else .25)
        yield from self.go(tool,3. if parked else 2.)
        yield self.hold(.15)
    def transfer(self,i,dest,buffer=False):
        preferred=np.sign(dest[0]) if abs(dest[0])>.2 and dest[1]>-1.05 else (np.sign(float(self.scene()['chair_frames'][i,0])) if dest[1]<-1.05 else 0.)
        yield from self.pick(i,preferred)
        yield from self.travel(i,dest,buffer)
        yield from self.put(i)
    def program(self):
        self.geom_targets=dict(self.targets)
        self.geometry()
        yield self.close('hand',seconds=.2)
        goals=np.array(self.scene()['goal_circle_indices'],int)
        circles=np.array(self.scene()['circle_frames'])[:,:2]
        if np.all(goals<0):
            for i in range(len(goals)):
                chair=np.array(self.scene()['chair_frames'][i,:3])
                yield from self.transfer(i,[chair[0],-.85])
            return
        pending=set(range(len(goals)));parked=None
        for _ in range(10):
            if not pending:break
            frames=np.array(self.scene()['chair_frames'])
            for i in list(pending):
                if np.linalg.norm(frames[i,:2]-circles[goals[i]])<.045:pending.remove(i)
            if not pending:break
            available=[i for i in pending if all(j==i or np.linalg.norm(frames[j,:2]-circles[goals[i]])>.47 for j in range(len(goals)))]
            if available:
                i=min(available)
                yield from self.transfer(i,circles[goals[i]],buffer=parked is not None)
                pending.remove(i)
                if i==parked:parked=None
            else:
                i=max(pending,key=lambda j:float(self.scene()['chair_heights'][j]))
                yield from self.transfer(i,[.60,-1.15])
                parked=i
                self.buffer_index=i
        yield self.hold(1.)
