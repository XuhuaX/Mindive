"""Dual X5 adaptation of JIAjindou/panda-control-analysis f7f64ab live.py and spatial.py."""
# Mindive: support packaged imports and both MuJoCo mass matrix APIs.
if __package__:
    from .task import Task,ik,mj,np,Path,home
else:
    from task import Task,ik,mj,np,Path,home
_NEW_MASS = 'd: mujoco.' in (mj.mj_fullM.__doc__ or '')
import os
ROOT=Path(__file__).resolve().parent
MOTION_SPEED=3
CAMS="""
<camera name="top" pos="-.124 .186 .855" xyaxes="1 0 0 0 .875 -.484" fovy="27"/>
<camera name="front" pos="-.04 -1.21 .54" xyaxes="1 0 0 0 .405 .914" fovy="36"/>
<camera name="side" pos=".76 -.16 .48" xyaxes="-.12 .993 0 -.39 -.047 .919" fovy="31"/>
<light pos=".4 .2 .7" dir="-.25 -.3 -1" directional="true" castshadow="false" diffuse=".20 .23 .27" specular=".13 .15 .18"/>
<light pos="-.3 .45 .48" dir=".1 -1 -.42" directional="true" castshadow="false" diffuse=".21 .21 .20" specular=".15 .15 .15"/>
<geom type="plane" pos="0 0 -.74" size="0 0 .1" material="slate" contype="0" conaffinity="0"/>
"""
def scene(task='fill_egg_holder', configure=None):
    xml=(ROOT/'scene.xml').read_text().replace('<worldbody>','<worldbody>'+CAMS)
    xml=xml.replace('<asset>', '''<asset>
    <texture name="ash" type="2d" builtin="flat" rgb1="1 1 1" width="1536" height="1536"/>
    <material name="desk" texture="ash" specular=".06" shininess=".22"/>
    <texture name="floorgrid" type="2d" builtin="checker" rgb1=".33 .40 .46" rgb2=".36 .43 .49" width="256" height="256"/>
    <material name="slate" texture="floorgrid" texrepeat="1 1" texuniform="true" specular="0"/>
    <texture type="skybox" builtin="gradient" rgb1=".25 .42 .63" rgb2=".83 .89 .94" width="256" height="1536"/>''')
    xml=xml.replace('offwidth="960" offheight="640"', 'offwidth="1800" offheight="1200"')
    xml=xml.replace('shadowsize="1024" offsamples="2"', 'shadowsize="4096" offsamples="4" numslices="64" numstacks="36"')
    xml=xml.replace('<visual>', '''<visual><map shadowclip=".36" znear=".02" zfar="10"/>
        <headlight ambient=".29 .29 .30" diffuse=".22 .22 .23" specular=".12 .12 .12"/>''')
    xml=xml.replace('rgba=".28 .35 .41 1"', 'material="desk"').replace('dir=".3 .4 -1"', 'dir=".38 .22 -1" diffuse=".46 .43 .40" specular=".26 .25 .24"')
    xml=xml.replace('file="x5/',f'file="{ROOT}/x5/')
    if task!='fill_egg_holder':
        if __package__:
            from .challenges import build_scene
        else:
            from challenges import build_scene
        xml=build_scene(task,xml)
    if configure: xml=configure(xml)
    m=mj.MjModel.from_xml_string(xml)
    # Seeded ash grain in MuJoCo's table material. All cameras share one world texture.
    tex=m.texture("ash")
    h,w=int(tex.height[0]),int(tex.width[0])
    rng=np.random.default_rng(61)
    y,x=np.mgrid[0:h,0:w].astype(np.float32)
    g=y+2*np.sin(.009*x+.023*y)+4*np.sin(.006*x+.01*y)
    grain=2*np.cos(1.3*g)+2*np.cos(.24*g)+1.3*np.sin(.065*g)+rng.normal(0,1.6,(h,w))
    for j in range(0,h,192):
        grain[j:j+192]+=rng.uniform(-4,4)
        grain[j:j+2]-=14
    rgb=np.clip(np.array([167,141,116])+grain[:,:,None],0,255).astype('uint8')
    addr=int(tex.adr[0])
    m.tex_data[addr:addr+rgb.size]=rgb.ravel()
    return m

class Curve:
    def __init__(self,state,goal,T):
        p,v,a=state
        self.T=T
        self.goal=goal.copy()
        h=goal-p
        b=v*T
        c=a*T*T/2
        self.coeff=np.array([p,b,c,10*h-6*b-3*c,-15*h+8*b+3*c,6*h-3*b-c])

    def at(self,t):
        u=min(t/self.T,1.)
        a,b,c,d,e,f=self.coeff
        return (a+u*(b+u*(c+u*(d+u*(e+u*f)))),
                (b+u*(2*c+u*(3*d+u*(4*e+u*5*f))))/self.T,
                (2*c+u*(6*d+u*(12*e+u*20*f)))/self.T**2)

class DisturbanceObserver:
    """Dual X5 variant of codex/payload-route 4fc0dbd observer.py.
    Frozen arm inertia and implicit Euler. Gripper DOFs are excluded.
    """
    def __init__(self, dt, velocity):
        self.gain=40.
        self.h=dt*self.gain
        self.shift=self.h*np.eye(len(velocity))
        self.z=-self.gain*velocity.copy()
        self.estimate=np.zeros_like(velocity)

    def update(self,inertia,velocity,net):
        p=self.gain*velocity
        self.estimate=np.linalg.solve(inertia+self.shift,inertia@(self.z+p)-self.h*net)
        self.z=self.estimate-p

class Bench:
    def __init__(self,mode,task="fill_egg_holder",configure=None):
        self.motion_speed=1
        self.mode=mode
        self.task=task
        if task=='fill_egg_holder':
            self.t=Task(scene(configure=configure))
        else:
            if __package__:
                from .challenges import Challenge
            else:
                from challenges import Challenge
            self.t=Challenge(scene(task,configure),task)
        self.m,self.d=self.t.m,self.t.d
        self.mass=np.empty((self.m.nv,self.m.nv))
        self.ids=np.r_[0:6,8:14]
        self.v=self.ids+self.m.nv-16
        if mode not in ('A','PD','FF','CTC','NDO'): raise ValueError(mode)
        if mode in ('CTC','NDO'):
            self.m.actuator_gainprm[self.ids,0]=1
            self.m.actuator_biasprm[self.ids]=0
            self.m.actuator_ctrlrange[self.ids]=[-100,100]
        self.reset()

    def reset(self):
        self.t.reset()
        self.observer=DisturbanceObserver(self.m.opt.timestep,self.d.qvel[self.v]) if self.mode=='NDO' else None
        self.q=home.copy()
        self.goals=[None,None]
        self.elapsed=0
        self.actions=0
        self.peak=0
        self.at28=None

    def tcp(self,i):
        b=self.d.body('LR'[i]+'6')
        return b.xpos+.144*b.xmat[::3]

    trace=None
    step_guard=None

    def step(self,q,dq,ddq):
        if self.step_guard: self.step_guard()
        m,d,k,v=self.m,self.d,self.ids,self.v
        d.ctrl[:]=q
        if self.mode in ('CTC','NDO'):
            if _NEW_MASS:
                mj.mj_fullM(m,d,self.mass)
            else:
                mj.mj_fullM(m,self.mass,d.qM)
            acc=ddq[k]+1600*(q[k]-d.qpos[-16:][k])+80*(dq[k]-d.qvel[v])
            inertia=self.mass[np.ix_(v,v)]
            d.ctrl[k]=inertia@acc
            if self.observer is not None:
                d.ctrl[k]-=self.observer.estimate
                # Both the command and force limits are +/-100 Nm on these axes.
                tau_cmd=np.clip(d.ctrl[k],*m.actuator_ctrlrange[k].T)
        elif self.mode=='FF':
            d.ctrl[k]+=40/4400*dq[k]
        # Gravity already compensated on X5. Add remaining dynamics bias.
        d.qfrc_applied[v]=d.qfrc_bias[v]-d.qfrc_gravcomp[v]
        if self.trace:self.trace.before(q,dq,ddq)
        if self.task=="insert_tubes": self.t.turn_fixture()
        self.t.run(1)
        if self.observer is not None:
            net=tau_cmd-m.dof_damping[v]*d.qvel[v]
            self.observer.update(inertia,d.qvel[v],net)
        self.elapsed+=1
        if self.elapsed==14000: self.at28=self.t.score
        if self.elapsed%5==0: self.peak=max(self.peak,self.t.score)

    def plan_action(self,i,action,value=None):
        if i not in (0,1): raise ValueError('arm')
        k=8*i
        start=self.goals[i]
        q0=self.q.copy()
        q1=q0.copy()
        p=None
        if action=='ready':
            p=np.array([.14 if i else -.19,-.27,.125])
        elif action=='home':
            q1[k:k+8]=home[:8]
        elif action in ('open','close'):
            q1[k+6:k+8]=.029 if action=='open' else .003
        elif action=='wait': pass
        else:
            if start is None: raise ValueError('Click Ready first.')
            p=start.copy()
            dirs=['right','left','forward','back','up','down']
            if action in dirs:
                if self.mode!='A' or value not in (1,2,5,10,20,50): raise ValueError('step')
                j=dirs.index(action)
                p[j//2]+=(-1)**j*value/1000
            elif action=='target' and self.mode!='A':
                if len(value)!=3: raise ValueError('xyz')
                p=np.array(value,float)/1000
            else: raise ValueError('action')
        if p is not None:
            if not np.all(np.isfinite(p)) or not .016<=p[2]<=.32 or p[1]<-.425 or abs(p[0])>.48:
                raise ValueError('Target outside the workspace.')
            q1[k:k+6]=ik(p,i)
            if action=='ready': q1[k+6:k+8]=.029
        cart=p is not None and start is not None
        delta=np.linalg.norm(p-start) if cart else 0
        n=round(500*max(.32,delta/.19,np.max(abs(q1-q0))/1.65))
        if cart:n=round(n/self.motion_speed)
        if action=='wait': n=250
        curve=Curve((np.zeros(1),np.zeros(1),np.zeros(1)),np.ones(1),n*.002)
        path=[]
        for j in range(n+1):
            u=curve.at(j*.002)[0][0]
            q=q0+(q1-q0)*u
            if cart: q[k:k+6]=ik(start+(p-start)*u,i)
            path.append(q)
        path=np.array(path)
        if np.max(abs(np.diff(path[:,self.ids],axis=0)))>.013: raise ValueError('Joint speed limit exceeded. Use a smaller step.')
        vel=np.gradient(path,.002,axis=0)
        acc=np.gradient(vel,.002,axis=0)
        return path,vel,acc,q1,p

    def act(self,i,action,value=None):
        path,vel,acc,q1,p=self.plan_action(i,action,value)
        n=len(path)-1
        if self.trace:self.trace.trajectory(i,action,value,n,q1)
        for j in range(1,n+1): self.step(path[j],vel[j],acc[j])
        self.q=q1
        if p is not None or action=='home': self.goals[i]=p
        for _ in range(140): self.step(q1,np.zeros(16),np.zeros(16))
        self.actions+=1

    def state(self):
        return dict(task=self.task,mode=self.mode,actions=self.actions,seconds=round(self.elapsed*.002,3),
            tcp=[(self.tcp(i)*1000).round(1).tolist() for i in range(2)],
            goal=[None if p is None else (p*1000).round(2).tolist() for p in self.goals],
            gap=[round(float(self.d.qpos[-16+i*8+6:-16+i*8+8 if not i else None].sum()*1000),1) for i in range(2)])
