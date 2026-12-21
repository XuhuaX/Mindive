from pathlib import Path
from math import pi,atan2,acos,hypot,sin,cos
import numpy as np
import mujoco as mj
# Mindive: also support package imports.
if __package__:
    from .build import slots
else:
    from build import slots
slots=np.array(slots)-[.155,.285]
SEAT_XY_TOL = 0.0005  # Allow sub-mm MuJoCo soft contact against tray walls.
SLOT_LIMIT = np.array([.036, .045]) + SEAT_XY_TOL
home=np.tile([0.]*6+[.044,.044],2)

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

class Task:
    def __init__(self, model=None):
        self.m=model if model is not None else mj.MjModel.from_xml_path(str(Path(__file__).with_name('scene.xml')))
        self.d=mj.MjData(self.m)
        self.frame=None
        self.reset()

    def reset(self):
        mj.mj_resetData(self.m,self.d)
        self.d.qpos[-16:]=home
        self.d.ctrl[:]=home
        self.ticks=0
        self.age=np.zeros((4,4),int)
        self.closed=0
        self.missing=set()
        self.previous=set()
        self.run(200)

    on_step=None
    def run(self,n):
        for _ in range(n):
            mj.mj_step(self.m,self.d)
            if self.on_step:self.on_step()
            self.ticks+=1
            if self.ticks%5==0: self.evaluate()
            if self.frame and self.ticks%40==0: self.frame(self)

    def move(self,p=None,w=.029,n=250,right=False,joint=False):
        k=8*right
        ctrl=self.d.ctrl[k:k+8]
        start=ctrl.copy()
        orig=self.d.body(('R' if right else 'L')+'6')
        xyz=orig.xpos+.144*orig.xmat[::3]
        goal=home[:8] if p is None else np.r_[ik(p,right),w,w]
        for t in np.linspace(0,1,n):
            f=t*t*(3-2*t)
            ctrl[:]=start+(goal-start)*f
            if not joint and p is not None:
                ctrl[:6]=ik(xyz+(p-xyz)*f,right)
            self.run(1)
        self.run(65)

    def egg(self,i): return self.d.body(f'egg{i}')

    def pick_position(self,i): return self.egg(i).xpos.copy()

    def transfer(self,i,j):
        if self.d.qpos[0]<1.7 or (self.missing and i not in self.missing):
            raise ValueError('Restore lid or missing egg first')
        p=self.pick_position(i)
        x,y=slots[j]
        self.move([*p[:2],.116],joint=True,n=550)
        self.move(p)
        self.move(p,.016,100)
        self.move([*p[:2],.116],.016)
        self.move([x,y,.116],.016,480)
        self.move([x,y,.032],.016)
        self.move([x,y,.032],.029,100)
        self.move([x,y,.116])
        self.move(None,.044,550)

    def lid(self,target):
        def knob(a):
            return np.array([.084,-.187-.10*cos(a),.053+.10*sin(a)])
        a=self.d.qpos[0]
        p=knob(a)
        self.move(p+[0,0,.041],.024,650,True,True)
        self.move(p,.024,200,True)
        self.move(p,.003,150,True)
        for u in np.linspace(0,1,800):
            self.d.ctrl[8:14]=ik(knob(a+(target-a)*u*u*(3-2*u)),True)
            self.run(1)
        self.run(60)
        self.move(knob(target),.024,150,True)
        self.move(knob(target)+[0,0,.041],.024,200,True)
        self.move(None,.044,650,True)

    @property
    def seated(self):
        return {int(i):int(j) for i,j in zip(*np.where(self.age>=20))}

    @property
    def score(self):
        n=len(self.seated)
        return 100 if n==4 and self.closed>=20 else [0,10,25,40,90][n]

    def evaluate(self):
        d=self.d
        contacts={frozenset(c.geom) for c in d.contact if c.dist<=1e-5}
        floor=self.m.geom('floor').id
        panel=self.m.geom('panel').id
        pads={self.m.geom(side+'pad'+n).id for side in 'LR' for n in '78'}
        clear=True
        for i in range(4):
            shell=self.m.geom(f'shell{i}').id
            b=self.egg(i)
            p=b.xpos
            ext=np.sqrt((.027**2-.02**2)*b.xmat[::3]**2+.02**2)
            clear &= frozenset((panel,shell)) not in contacts
            v=d.qvel[1+i*6:7+i*6]
            ok=(not any(shell in pair and pair & pads for pair in contacts) and frozenset((shell,floor)) in contacts
                and v[:3]@v[:3]<.005**2 and v[3:]@v[3:]<.15**2 and p[2]+ext[2]<.05)
            inside=np.all(abs(p[:2]-slots)+ext[:2]<=SLOT_LIMIT,axis=1)
            self.age[i]=(self.age[i]+1)*(inside & ok)
        seated=set(self.seated)
        self.missing.update(self.previous-seated)
        self.missing-=seated
        self.previous=seated

        done=(len(seated)==4 and clear and abs(d.qpos[0])<.015 and abs(d.qvel[0])<.03
              and np.max(abs(d.qpos[-16:]-home))<.003 and np.max(abs(d.qvel[-16:]))<.03)
        self.closed=self.closed+1 if done else 0

    def demo(self,fault=False):
        injected=False
        for _ in range(8):
            if len(self.seated)==4: break
            if fault and not injected and len(self.seated)==2:
                self.lid(0)
                assert abs(self.d.qpos[0])<.015
                injected=True
            if self.d.qpos[0]<1.7:
                self.lid(2.28)
                if fault and injected:
                    # Test disturbance only, outside the controller.
                    self.d.qpos[1:8]=self.m.qpos0[1:8]
                    self.d.qvel[1:7]=0
                    self.run(200)
                    assert self.missing=={0} and self.score==10
                    print('Recovered lid, displaced egg',self.score)
            i=min(self.missing or (set(range(4))-self.seated.keys()))
            j=min(set(range(4))-set(self.seated.values()))
            self.transfer(i,j)
            print(round(self.d.time,2),self.score,self.seated)
            assert self.seated.get(i)==j
        assert self.score==90
        self.lid(0)
        self.run(300)
        print(round(self.d.time,2),self.score,self.d.qpos[0],max(abs(self.d.qpos[-16:]-home)))
        assert self.score==100

if __name__=='__main__':
    import sys
    Task().demo('--fault' in sys.argv)
