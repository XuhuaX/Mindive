"""Isaac adapter for SuperServo X5 ROUTE (console3d, x5_live and task)."""
import copy
from dataclasses import replace
from math import atan2, hypot, pi, acos
import numpy as np
from superservo.route import optimize, parse
from views import calibration

# Upstream task.ik: validate Cartesian plans and compute the Ready joint pose.
def ik(p,right=False):
    x,y,z=p
    x+=-.3 if right else .3
    y+=.45
    yaw=atan2(y,x)+.0005/hypot(x,y)
    r=hypot(x,y)-.02
    h=z+.144+.0967-.1005
    a,b=.264,hypot(.245,.056)
    d=hypot(r,h)
    u=atan2(h,r)
    q2=pi-u-acos((a*a+d*d-b*b)/(2*a*d))
    pitch=atan2(.056,.245)-u+acos((b*b+d*d-a*a)/(2*b*d))
    return [yaw-pi/2,q2,q2-pitch,pitch-pi/2,0,yaw-pi if right else yaw]


class Arm:
    def __init__(self, side):
        self.side=side
        self.ready=False
        self.pose=None
        self.rows=[]
        self.pieces=[]
        self.index=self.edits=self.attempts=0
        self.elapsed=self.hold=0.
        self.rate=1.
        self.message=''
        self.error=''

    @property
    def busy(self):
        return not self.error and bool(self.pose or self.hold or self.index<len(self.rows))

    @property
    def remaining(self):
        if self.hold:
            return self.hold
        if self.index<len(self.pieces):
            return self.pieces[self.index].T-self.elapsed
        return 0.

    @property
    def locked(self):
        return self.index + int(self.index<len(self.rows) and not self.hold and self.remaining<.25)

    def info(self):
        path=[]
        if self.busy and not self.pose:
            for i in range(self.index,len(self.pieces)):
                p=self.pieces[i]
                ts=np.linspace(self.elapsed,p.T,24) if i==self.index else np.linspace(0,p.T,10)[1:]
                path.extend((p.at(t)[0]*1000).round(2).tolist() for t in ts)
        return dict(arm=self.side,done=self.index,edits=self.edits,locked=self.locked,
                    rows=[[*p.xyz,p.seconds,p.action] for p in self.rows],path=path,
                    message=self.error or self.message,rate=self.rate,pose=self.pose,
                    remaining=round(self.remaining,3),hold=bool(self.hold),busy=self.busy,
                    status='stopped' if self.error else 'moving' if self.busy else 'ready' if self.ready else 'home')

    def submit(self,c,tcp):
        if self.error or self.pose or not self.ready:
            raise ValueError('Select L or R and wait for Ready')
        editing=self.busy
        if c['cmd']=='patch':
            if not editing:
                raise ValueError('No active route')
            number,line=c['text'].strip().split(maxsplit=1)
            n=int(number)-1
            if not 0<=n<len(self.rows):
                raise ValueError('Choose an existing row number')
            rows=self.rows.copy()
            point,=parse(line,minimum=1)
            rows[n]=point
        else:
            if any(not x.strip() for x in c['text'].strip().splitlines()):
                raise ValueError('Remove blank lines before submitting')
            rows=parse(c['text'])
        rate=float(c.get('rate',self.rate))
        if not .25<=rate<=5:
            raise ValueError('Use speed 0.25 to 5')
        first=self.locked if editing else 0
        if rows[:first]!=self.rows[:first] or len(rows)<=first:
            raise ValueError(f'Rows 1 to {first} locked. Keep them unchanged.')
        active=editing and not self.hold
        if active and rows[self.index].seconds!=self.rows[self.index].seconds:
            raise ValueError('Keep current segment duration unchanged.')
        if self.rows==rows and rate==self.rate:
            raise ValueError('Plan unchanged' if editing else 'Plan completed. Enter new points.')
        start=(np.array(tcp)/1000,np.zeros(3),np.zeros(3))
        remaining=None
        if editing:
            if first>self.index or self.hold:
                prev=self.pieces[first-1]
                start=prev.at(prev.T)
            else:
                start=self.pieces[first].at(self.elapsed)
                remaining=self.remaining
        scaled=[replace(p,seconds=p.seconds/rate) for p in rows[first:]]
        pieces=optimize(start,scaled,.002,remaining)
        for p in pieces:
            for t in np.linspace(0,p.T,max(15,int(p.T/.02))):
                xyz=p.at(t)[0]
                if not .015999999<=xyz[2]<=.320000001 or xyz[1]<-.4250001 or abs(xyz[0])>.48:
                    raise ValueError('Path leaves X5 workspace')
                if abs(ik(xyz,self.side=='right')[5])>3.14:
                    raise ValueError('Wrist limit')
        if not editing:
            self.index=self.edits=0
        else:
            self.edits+=1
        if first==self.index:
            self.elapsed=self.attempts=0
        self.pieces=self.pieces[:first]+pieces
        self.rows,self.rate=rows,rate
        duration=sum(p.T+.7*(r.action in ('open','close')) for p,r in zip(self.pieces,rows))
        self.message=f'{len(rows)} waypoints  |  {duration:.3f} s planned  |  Grey rows locked. Green curve = remaining path.'

    def step(self,a,jog,dt):
        if self.pose:
            ready=self.pose=='ready'
            dest=ik([.14 if self.side=='right' else -.19,-.27,.125],self.side=='right') if ready else np.zeros(6)
            if np.max(abs(np.deg2rad(a['joints'])-dest))<.005 and self.attempts:
                self.ready=ready
                self.message=self.pose.upper()
                self.pose=None
                self.attempts=0
                return False
            if self.attempts>=45:
                raise ValueError('Pose not reached')
            self.attempts+=1
            jog(dict(op='jog',arm=self.side,kind=self.pose,joints=dest,bounded=True,preset='fine'))
            return True
        if self.hold:
            self.hold=max(0.,round(self.hold-dt,6))
            return False
        piece=self.pieces[self.index]
        pos=np.array(a['tcp'])
        t=min(piece.T,round(self.elapsed+dt,6))
        delta=piece.at(t)[0]*1000-pos
        d=np.linalg.norm(delta)
        if d<=.8:
            self.elapsed=t
            if t<piece.T:
                return False
            action=self.rows[self.index].action
            if action in ('open','close'):
                jog(dict(op='jog',arm=self.side,preset='fine',kind='gripper',direction=1 if action=='open' else -1))
                self.hold=round(max(0.,.7-dt),6)
            self.index+=1
            self.elapsed=self.attempts=0
            return bool(self.hold)
        if self.attempts>=18:
            raise ValueError('Tracking stalled at row '+str(self.index+1))
        jog(dict(op='stick',sticks={self.side:dict(kind='position',preset='large',vector=(delta/max(15.,d*1.5)).tolist())}))
        if d<=10 and t<piece.T:
            self.elapsed=t
            self.attempts=0
        else:
            self.attempts+=1
        return True


class Studio:
    def __init__(self):
        self.arms={side:Arm(side) for side in ('left','right')}
        self.paused=False
        self.arm='left'


    @property
    def busy(self):
        return any(a.busy for a in self.arms.values())

    @property
    def state(self):
        if self.paused:return 'paused'
        return 'moving' if self.busy else 'idle'

    def info(self):
        plans={k:a.info() for k,a in self.arms.items()}
        return dict(plans[self.arm],status=self.state,plans=plans,
                    ready={k:a.ready for k,a in self.arms.items()})

    def command(self,c,arms,jog):
        cmd=c['cmd']
        a=self.arms[c['arm']]
        if cmd=='reset':
            if a.busy:raise ValueError('Wait for motion to finish')
            a.rows=[];a.pieces=[];a.index=a.edits=0
            a.error=a.message=''
            return False
        if cmd in ('pause','resume'):
            self.paused=cmd=='pause'
            return False
        if cmd in ('ready','home'):
            if a.busy:raise ValueError('Wait for motion to finish')
            if cmd=='ready' and a.ready:raise ValueError('Already at work pose')
            a.__init__(c['arm'])
            a.pose=cmd
        else:
            a.submit(c,arms[a.side]['tcp'])
        self.arm=a.side
        return False

    def step(self,arms,jog,dt):
        # Compute both requests against one observation. Commit progress only
        # after the combined Isaac action succeeds (including IK for both arms).
        pending={}
        commands={}
        for side,arm in self.arms.items():
            if arm.busy:
                pending[side]=copy.copy(arm)
                pending[side].step(arms[side],lambda c: commands.update(
                    c['sticks'] if c['op']=='stick' else {side:c}),dt)
        if commands:
            jog(dict(op='route',sticks=commands))
        self.arms.update(pending)
        return bool(commands)

def unproject(frame,x,y):
    depth,K,T,z0=calibration(frame)
    h,w=depth.shape
    if not (0<=x<1 and 0<=y<1 and K[0,0]>1):
        raise ValueError('Invalid pixel or calibration')
    u,v=int(x*w),int(y*h)
    z=float(depth[v,u])
    if not 0<z<5:
        raise ValueError('No surface depth')
    # USD cameras look down local -Z with +Y up.
    local=np.linalg.solve(K,[u+.5,v+.5,1])*z*[1,-1,-1]
    return ((T[:3,:3]@local+T[:3,3]-[0,0,z0])*1000).round(2).tolist()
