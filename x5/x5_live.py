"""X5 port of JIAjindou/panda-control-analysis @ 4fc0dbd live.py.
Upstream reference, target, submit and next_piece with X5 validation hooks."""
import numpy as np
# Mindive: also support package imports.
if __package__:
    from .route import optimize
    from .control import ik,home,MOTION_SPEED
else:
    from route import optimize
    from control import ik,home,MOTION_SPEED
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


class Live:

    dt=.002
    def __init__(self,owner,i):
        self.owner=owner
        self.lock=owner.lock
        self.i=i
        self.error=''
        self.curve=self.joint=None
        self.plan=[]
        self.tail=[]
        self.closed=self.dwelling=self.ready=False
        self.hold=owner.b.tcp(i).copy()
        self.edits=self.steps=self.done=self.index=self.count=0
        self.gate_start=None

    def log(self,kind,**kw):
        self.owner.trace.event(kind,arm='LR'[self.i],**kw)
        if kind=='grip':self.log('grip_command',command='close' if self.closed else 'open')

    def validate(self,pieces):
        for c in pieces:
            # Check X5 reach and wrist limits before replacing the executing plan.
            for t in np.linspace(0,c.T,max(15,int(c.T/.02))):
                xyz=c.at(t)[0]
                if xyz[2]<.016-1e-9 or xyz[2]>.32+1e-9 or xyz[1]<-.4250001 or abs(xyz[0])>.48:
                    raise ValueError('Path leaves X5 workspace')
                if abs(ik(xyz,self.i)[5])>3.14:raise ValueError('Wrist limit')

    def begin_joint(self,ready):
        if self.curve or self.joint:raise ValueError('Wait for motion to finish')
        if ready and self.ready:raise ValueError('Already at work pose')
        q=self.owner.b.q[8*self.i:8*self.i+8].copy()
        self.hold=np.array([.14 if self.i else -.19,-.27,.125])
        if self.owner.b.task=='insert_tubes':
            self.hold=np.array([.30 if self.i else -.30,-.26,.19])
        dest=np.r_[ik(self.hold,self.i),.029,.029] if ready else home[:8]
        self.closed=False
        self.ready=ready
        self.plan=[];self.done=0
        self.joint=Curve((q,np.zeros(8),np.zeros(8)),dest,max(.32,np.max(abs(q-dest))/1.65))
        self.jstep=0

    def sample(self,q,v,a):
        k=self.i*8
        if self.joint:
            self.jstep+=1
            q[k:k+8],v[k:k+8],a[k:k+8]=self.joint.at(self.jstep*self.dt)
            if self.jstep*self.dt>=self.joint.T:self.joint=None
            return
        if not self.ready:return
        if self.curve:
            self.index+=1
            p,vel,acc=self.reference()
            # Directional derivatives of X5 inverse kinematics at the TCP reference.
            h=self.dt
            center=np.array(ik(p,self.i))
            minus=np.array(ik(p-h*vel+.5*h*h*acc,self.i))
            plus=np.array(ik(p+h*vel+.5*h*h*acc,self.i))
            q[k:k+6]=center
            v[k:k+6]=(plus-minus)/(2*h)
            a[k:k+6]=(plus+minus-2*center)/h**2
            if self.index==self.count:
                if self.plan:self.next_piece()
                else:
                    self.hold=self.curve.goal
                    self.curve=None
        q[k+6:k+8]=.003 if self.closed else .029

    def reference(self):
        if self.curve is not None:
            return self.curve.at(self.index*self.dt)
        return self.hold.copy(),np.zeros(3),np.zeros(3)

    def references(self):
        while True:
            yield (*self.reference(),0 if self.closed else 255)

    def install(self,curve):
        self.curve=curve
        self.index=0
        self.count=round(curve.T/self.dt)

    def submit(self,points):
        """Commit the complete revision only after the new suffix solves."""
        with self.lock:
            if self.error:
                raise ValueError('Reset after a fault.')
            if self.curve and not self.plan:
                raise ValueError('Reset before switching to a route.')
            editing=bool(self.plan)
            if editing and self.curve is None:
                raise ValueError('Route finished. Reset for a new run.')
            freeze=self.curve is not None and (self.dwelling or (self.count-self.index)*self.dt<.25)
            first=self.done+int(freeze and not self.dwelling)
            if points[:first]!=self.plan[:first] or len(points)<=first:
                raise ValueError(f'Rows 1 to {first} locked. Keep them unchanged.')
            if points==self.plan:raise ValueError('Plan unchanged')
            if freeze:
                state=self.curve.at(self.curve.T)
                remaining=None
            else:
                state=self.reference()
                remaining=None
                if editing:
                    remaining=(self.count-self.index)*self.dt
                    if points[first].seconds!=self.plan[first].seconds:
                        raise ValueError('Keep current segment duration unchanged.')
            pieces=optimize(state,points[first:],self.dt,remaining)
            self.validate(pieces)
            if not freeze:
                self.install(pieces.pop(0))
            self.tail=pieces
            previous=self.plan
            self.plan=points.copy()
            self.started=self.pending=True
            self.edits+=int(editing)
            self.steps+=1
            self.log('revision' if editing else 'route',first=first+1,points=[vars(p) for p in points],
                     changed=sum(x!=y for x,y in zip(previous,points))+abs(len(previous)-len(points)) if editing else 0)

    def next_piece(self):
        self.hold=self.curve.goal.copy()
        if not self.dwelling:
            p=self.plan[self.done]
            self.done+=1
            self.log('reached',row=self.done)
            if p.action in ('close','open'):
                self.closed=p.action=='close'
                self.dwelling=True
                self.install(Curve((self.hold,np.zeros(3),np.zeros(3)),self.hold,.7))
                self.log('grip')
                return
        self.dwelling=False
        if self.tail:
            self.install(self.tail.pop(0))
        else:
            self.curve=None
            self.log('route_end')

    def target(self,goal,T,manual=True):
        with self.lock:
            if self.error:
                raise ValueError('Reset after a simulation fault.')
            state=self.reference()
            if not .2<=T<=8 or np.linalg.norm(goal-state[0])/T>.5:
                raise ValueError('Use 0.2 to 8 seconds and average speed below 500 mm/s.')
            T/=MOTION_SPEED
            if manual:
                self.demo=[]
            editing=self.curve is not None and self.index<self.count
            self.edits+=int(editing)
            self.validate([Curve(state,goal,round(T/self.dt)*self.dt)])
            self.index=0
            self.count=round(T/self.dt)
            self.curve=Curve(state,goal,self.count*self.dt)
            self.steps+=1
            self.paused=False
            self.started=True
            self.pending=True
            self.log('redirect' if editing else 'move',xyz=goal.tolist(),duration=T,manual=manual)

    def grip(self,closed):
        with self.lock:
            if self.error:
                raise ValueError('Reset after a simulation fault.')
            self.demo=[]
            self.closed=closed
            self.started=True
            self.log('grip')

