"""Adapt SuperServo X5 Live to the shared Mindive route protocol."""
from dataclasses import replace
import threading

import numpy as np

from x5.route import parse
from x5.x5_live import Live


class Arm(Live):
    def __init__(self,owner,i):
        super().__init__(owner,i)
        self.rate=1.
        self.rows=[]
        self.message=''

    def log(self,kind,**kw):
        # The web console reports state instead of recording benchmark traces.
        if kind=='route_end':
            self.message='Route complete'

    @property
    def busy(self):
        return self.joint is not None or self.curve is not None

    def submit_web(self,c):
        if self.joint or not self.ready:
            raise ValueError('Select TCP and wait for READY')
        rate=float(c.get('rate',self.rate))
        if not .25<=rate<=5:
            raise ValueError('Use speed 0.25 to 5')
        if c['cmd']=='patch':
            if not self.curve:
                raise ValueError('No active route')
            number,text=c['text'].strip().split(maxsplit=1)
            index=int(number)-1
            if not 0<=index<len(self.rows):
                raise ValueError('Choose an existing row')
            rows=self.rows.copy()
            rows[index],=parse(text,minimum=1)
        else:
            rows=parse(c['text'])
        scaled=[replace(p,seconds=p.seconds/rate) for p in rows]
        if self.curve:
            for j in range(min(self.done+int(not self.dwelling),len(rows))):
                if rows[j].seconds!=self.rows[j].seconds:
                    raise ValueError('Keep started segment durations unchanged')
                scaled[j]=replace(scaled[j],seconds=self.plan[j].seconds)
        elif scaled==self.plan:
            raise ValueError('Plan completed. Clear draft or enter new points.')
        old=self.plan,self.done,self.edits
        if not self.curve:
            self.plan,self.done,self.edits=[],0,0
        try:
            self.submit(scaled)
        except Exception:
            self.plan,self.done,self.edits=old
            raise
        self.rows,self.rate=rows,rate
        self.message=f'{len(rows)} waypoints · {rate:g}× · NDO'

    def info(self):
        remaining=(self.count-self.index)*self.dt if self.curve else 0.
        pose=('ready' if self.ready else 'home') if self.joint else None
        path=[]
        if self.curve:
            for i,piece in enumerate([self.curve,*self.tail]):
                start=self.index*self.dt if i==0 else 0.
                for t in np.linspace(start,piece.T,24 if i==0 else 10):
                    path.append((piece.at(t)[0]*1000).round(2).tolist())
        return dict(arm=('left','right')[self.i],done=self.done,edits=self.edits,
                    locked=self.done+int(bool(self.curve) and not self.dwelling and remaining<.25),
                    rows=[[*r.xyz,r.seconds,r.action] for r in self.rows],path=path,
                    message=self.error or self.message,rate=self.rate,pose=pose,
                    remaining=round(remaining,3),hold=self.dwelling,busy=self.busy,
                    status='stopped' if self.error else 'moving' if self.busy else 'ready' if self.ready else 'home')


class Routes:
    def __init__(self,scene):
        self.scene=scene
        self.b=scene.bench
        self.lock=threading.RLock()
        self.arms={s:Arm(self,i) for i,s in enumerate(('left','right'))}
        self.paused=False
        self.arm='left'

    @property
    def busy(self):
        return any(a.busy for a in self.arms.values())

    def info(self):
        plans={s:a.info() for s,a in self.arms.items()}
        return dict(plans[self.arm],status='paused' if self.paused else 'moving' if self.busy else 'idle',
                    plans=plans,ready={s:a.ready and not a.joint for s,a in self.arms.items()})

    def command(self,c,arms,jog):
        side,cmd=c['arm'],c['cmd']
        a=self.arms[side]
        if cmd in ('pause','resume'):
            self.paused=cmd=='pause'
            return
        if cmd=='reset':
            if a.busy:
                raise ValueError('Wait for motion to finish')
            a.rows,a.plan,a.tail=[],[],[]
            a.done=a.edits=0
            a.message=a.error=''
        elif cmd in ('ready','home'):
            a.begin_joint(cmd=='ready')
            a.rows,a.tail=[],[]
            a.message=a.error=''
            a.edits=0
        else:
            a.submit_web(c)
        self.arm=side

    def step(self,feedback,jog,dt):
        self.scene.integrate(self.arms.values())
        return True
