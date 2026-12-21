"""Bundled X5 scene, standalone MuJoCo physics and damped Jacobian control."""
import io
import re
from copy import copy
from collections import deque
from threading import Thread, Event
from x5.control import Bench
from views import project_matrix
from backends.mujoco_route import Routes

import mujoco as mj
import numpy as np
from PIL import Image

from backends.base import MUJOCO, Simulation
from server import Console, JOG_STEPS


CAMERAS={'cam_head':'top','side':'side','cam_left_wrist':'left_wrist','cam_right_wrist':'right_wrist'}


def configure(xml):
    if 'name="turnover"' in xml:
        xml=re.sub('<camera name="top"[^>]*/>', '<camera name="top" pos="0 -.39 1.02" xyaxes="1 0 0 0 1 .13" fovy="34"/>',xml)
        # Right diagonal, 45 degrees around the table and 25 degrees down.
        xml=re.sub('<camera name="side"[^>]*/>', '<camera name="side" pos=".48 .22 .3565" xyaxes="-1 1 0 -1 -1 3.032791" fovy="34"/>',xml)
    # Camera-only edits. The X5 link's +X points toward the tool.
    for side,link in [('left','L'),('right','R')]:
        camera=f'<camera name="{side}_wrist" pos=".025 0 .072" xyaxes="0 -1 0 .52 0 1" fovy="75"/>'
        xml=re.sub(f'<body name="{link}6"[^>]*>',lambda m:m.group()+camera,xml,count=1)
    return (xml.replace('shadowsize="4096" offsamples="4"','shadowsize="1024" offsamples="0"')
               .replace('offwidth="1800" offheight="1200"','offwidth="640" offheight="480"')
               .replace('znear=".02"','znear=".005"'))


class X5:
    def __init__(self,task='fill_egg_holder'):
        self.bench=Bench('NDO',task,configure=configure)
        self.model,self.data=self.bench.m,self.bench.d
        if not np.isclose(self.model.opt.timestep,.002):
            raise RuntimeError('X5 Live requires a 2 ms physics step')
        self.steps=20
        self.renderer=None
        self.origin=self.data.time
        mj.mj_forward(self.model,self.data)

    def reset(self):
        self.bench.reset()
        self.origin=self.data.time
        mj.mj_forward(self.model,self.data)

    def integrate(self,arms=()):
        b=self.bench
        for _ in range(self.steps):
            q=b.q.copy()
            v,a=np.zeros(16),np.zeros(16)
            for arm in arms:
                arm.sample(q,v,a)
            b.step(q,v,a)
            b.q=q
        mj.mj_forward(self.model,self.data)

    def advance(self, action=None):
        self.integrate()

    def tool(self, side):
        link=self.data.body('L6' if side=='left' else 'R6')
        return link,link.xpos+.144*link.xmat[::3]

    def jog(self, command):
        targets=command['sticks'] if command['op']=='stick' else {command['arm']:command}
        ctrl=self.bench.q.copy()
        for side,c in targets.items():
            i=0 if side=='left' else 8
            goal=ctrl[i:i+8]
            kind=c['kind']
            distance,deg=JOG_STEPS[c['preset']]
            if kind=='home':
                goal[:6]=0
                goal[6:]=.044
            elif kind=='gripper':
                goal[6:]=.044 if c['direction']>0 else 0
            elif kind=='joint':
                goal[c['axis']]+=np.deg2rad(deg)*c['direction']
            else:
                if kind=='velocity':
                    delta=np.array(c['delta'])
                else:
                    v=np.array(c['vector']) if 'vector' in c else np.eye(3)[c['axis']]*c['direction']
                    delta=np.zeros(6)
                    if kind=='position':
                        delta[:3]=v*distance
                    else:
                        delta[3:]=v*np.deg2rad(deg)
                link,pos=self.tool(side)
                jac=np.zeros((6,self.model.nv))
                mj.mj_jac(self.model,self.data,jac[:3],jac[3:],pos,link.id)
                j=jac[:,self.model.nv-16+i:self.model.nv-16+i+6]
                dq=j.T@np.linalg.solve(j@j.T+.0004*np.eye(6),delta)
                goal[:6]+=dq/max(1.,np.max(np.abs(dq))/.12)
        self.bench.q=np.clip(ctrl,*self.model.jnt_range[-16:].T)
        # Let discrete jog targets settle under the torque controller.
        for _ in range(8 if command["op"]=="jog" else 1):
            self.advance()

    def telemetry(self):
        arms={}
        for side,i in [('left',0),('right',8)]:
            link,pos=self.tool(side)
            q=self.data.qpos[-16:][i:i+8]
            gap=1000*sum(q[6:])
            r=link.xmat.reshape(3,3)
            rpy=np.array([np.arctan2(r[2,1],r[2,2]),np.arcsin(np.clip(-r[2,0],-1,1)),
                          np.arctan2(r[1,0],r[0,0])])
            pads=[self.model.geom(('L' if side=='left' else 'R')+'pad'+n).id for n in '78']
            contacts=[{int(c.geom[1] if c.geom[0]==pad else c.geom[0]) for c in self.data.contact
                       if pad in c.geom and c.dist<=1e-5} for pad in pads]
            arms[side]=dict(dual=bool(contacts[0]&contacts[1]),joints=np.rad2deg(q[:6]).tolist(),position=(pos*1000).tolist(),
                            tcp=(pos*1000).tolist(),rotation=np.rad2deg(rpy).tolist(),
                            opening=round(gap/88*100),gap=round(gap,2))
        return arms

    def render(self,data):
        w,h=480,360
        if self.renderer is None:
            self.renderer=mj.Renderer(self.model,height=h,width=w)
        r=self.renderer
        frames,depths={},{}
        for name,cam in CAMERAS.items():
            r.update_scene(data,camera=cam)
            # Wrist views do not need the overview's shadow map.
            r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=name=='cam_head'
            r.disable_depth_rendering()
            with io.BytesIO() as image:
                Image.fromarray(r.render()).save(image,'JPEG',quality=85)
                frames[name]=('image/jpeg',image.getvalue())
            r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]=False
            r.enable_depth_rendering()
            depth=r.render().copy()
            idx=self.model.camera(cam).id
            f=.5*h/np.tan(np.deg2rad(self.model.cam_fovy[idx])*.5)
            K=np.array([[f,0,w/2],[0,f,h/2],[0,0,1]])
            T=np.eye(4)
            T[:3,:3]=data.cam_xmat[idx].reshape(3,3)
            T[:3,3]=data.cam_xpos[idx]
            depths[name]=(depth,K,T,0.)
        return frames,depths


def tube_routes():
    """Per-arm examples in millimetres, one pair per rack slot."""
    from x5.challenges import FIXTURE_MM, TUBES, HOLES
    cx,cy,cz=FIXTURE_MM
    def rows(points):
        return '\n'.join(f'{x} {y} {z} 1 {action}' for x,y,z,action in points)
    return [dict(
        left=rows([(x,y,145,'stop'),(x,y,34,'close'),(x,y,145,'stop'),
                   (cx,cy,145,'stop'),(cx,cy,cz+1,'open'),(cx,cy,180,'stop'),(-255,-260,180,'stop')]),
        right=rows([(cx,cy,185,'stop'),(cx,cy,cz+24,'close'),(cx,cy,185,'stop'),
                    (u,v,185,'stop'),(u,v,81,'open'),(u,v,185,'stop'),(255,-260,180,'stop')]))
        for (x,y),(u,v) in zip(TUBES,HOLES)]


def launch(task='fill_egg_holder'):
    scene=X5(task)
    title={'fill_egg_holder':'Egg holder','insert_tubes':'管件插装 · Insert Tubes'}[task]
    console=Console(MUJOCO,'X5 · '+title)
    console.update(taskId=task, tubeRoutes=tube_routes() if task=='insert_tubes' else None)
    # Keep the OpenGL context on the main thread on macOS. Only the physics
    # thread touches live MjData. All eight images share one immutable snapshot.
    snapshots=deque(maxlen=1)
    wake=Event()

    def capture(tick):
        t=scene.bench.t
        fixture=None
        if task=='insert_tubes':
            fixture={1:'翻转中',-1:'复位中',0:'竖直待取' if t.tilt else '水平待料'}[t.turning]
        console.update(fixture=fixture,arms=scene.telemetry(),simTime=scene.data.time-scene.origin,
                       controller=dict(mode=scene.bench.mode,hz=500,steps=scene.bench.elapsed,
                                       score=scene.bench.t.score))
        snapshots.append((console.frame_epoch,tick,copy(scene.data)))
        wake.set()

    backend=Simulation(scene.advance,scene.reset,capture,scene.jog,
                       completed=lambda: scene.bench.t.score==100,
                       dt=scene.steps*scene.model.opt.timestep,
                       route_factory=lambda: Routes(scene))
    try:
        with console.serve():
            worker=Thread(target=console.attach,args=(backend,),daemon=True)
            worker.start()
            while worker.is_alive():
                if not wake.wait(.5):
                    continue
                wake.clear()
                if not snapshots:
                    continue
                epoch,tick,data=snapshots.pop()
                frames,depths=scene.render(data)
                console.publish(frames,epoch=epoch,depth=depths,frameTick=tick,
                                projections={k:project_matrix(v) for k,v in depths.items()})
    finally:
        if scene.renderer is not None:
            scene.renderer.close()
