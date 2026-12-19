"""Reproduce completed X5 episodes plus an independent known-geometry reach test."""
from control import Bench, ROOT, ik, np
import json,csv
from math import hypot,sin,cos
def scripted():
    yield 0,'ready',None
    for y in [-238,-332]:
        for x in [-308,-232]:
            for p in ([x,y,115],[x,y,28],'close',[x,y,115],[x+230,y,115],[x+230,y,32],'open',[x+230,y,115]):
                yield (0,p,None) if isinstance(p,str) else (0,'target',p)
    yield 0,'home',None
    yield 1,'ready',None
    for p in ([140,-270,169],[84,-122,169],[84,-122,129],'close',*[ [84,y,z] for y,z in [(-142,139),(-162,149),(-182,154),(-202,154),(-222,149),(-242,139),(-262,119),(-282,99),(-287,54)] ],'open','home'):
        yield (1,p,None) if isinstance(p,str) else (1,'target',p)

def evaluate(mode,source,commands,logs=None):
    b=Bench(mode)
    if logs: logs(b)
    m,d=b.m,b.d
    pads=[m.geom('Rpad'+i).id for i in '78']
    knob=m.geom('knob').id
    ids={m.body('R'+str(i)).id for i in range(1,9)}
    gbody=m.geom_bodyid
    lid=m.body('lid').id
    stats=dict(mode=mode,source=source,dual_knob_steps=0,other_right_contact_steps=0,
               min_hinge_rad=3.,min_arm_joint_margin_rad=10.,min_tcp_to_knob_mm=1e3,peak_right_rad_s=0.)
    step=b.step
    def monitor(*args):
        step(*args)
        if not active:return
        touch=set()
        extra=False
        for u,v in d.contact.geom:
            if u==knob:touch.add(v)
            if v==knob:touch.add(u)
            if gbody[u] in ids or gbody[v] in ids:
                if lid not in (gbody[u],gbody[v]) or knob not in (u,v):extra=True
        stats['dual_knob_steps']+=int(all(p in touch for p in pads))
        stats['other_right_contact_steps']+=int(extra)
        stats['min_hinge_rad']=min(stats['min_hinge_rad'],d.qpos[0])
        stats['min_tcp_to_knob_mm']=min(stats['min_tcp_to_knob_mm'],1000*np.linalg.norm(b.tcp(1)-d.geom('knob').xpos))
        q=d.qpos[-8:-2]
        r=m.jnt_range[-8:-2]
        stats['min_arm_joint_margin_rad']=min(stats['min_arm_joint_margin_rad'],min(q-r[:,0]),min(r[:,1]-q))
        stats['peak_right_rad_s']=max(stats['peak_right_rad_s'],max(abs(d.qvel[-8:-2])))
    b.step=monitor
    err=0
    class Stop(Exception):pass
    def guard():
        if end is not None and b.elapsed>=end:raise Stop()
    b.step_guard=guard
    for idx,(arm,a,v,expected,end) in enumerate(commands):
        active=arm==1
        try:b.act(arm,a,v)
        except Stop:pass
        if expected is not None:err=max(err,np.max(abs(np.array(b.state()['tcp'])-expected)))
    if stats["min_hinge_rad"]==3.:
        for key in list(stats)[4:]:stats[key]="NA"
    stats.update(decisions_executed=idx+1,final_hinge_rad=d.qpos[0],final_score=b.t.score,max_replay_tcp_delta_mm=err if source!='reference' else 'NA')
    return stats

if __name__=='__main__':
    rows=[]
    for mode in ['PD','FF','CTC']:
        rows.append(evaluate(mode,'reference',((*c,None,None) for c in scripted())))
    for p in sorted((ROOT/'runs').glob('*.jsonl')):
        events=[json.loads(t) for t in p.read_text().splitlines()]
        if not events or 'TRIO' not in events[0].get('batch','') or events[-1]['command']!=['finish']:continue

        cmds=[(*e['command'],np.array(e['tcp']),round(e['seconds']*500) if e.get('partial') else None) for e in events if isinstance(e['command'][0],int)]
        rows.append(evaluate(events[0]['mode'],p.stem,cmds))
    with (ROOT/'reach_check.csv').open('w') as f:
        out=csv.DictWriter(f,fieldnames=rows[0]);out.writeheader();out.writerows(rows)
    margin=[]
    for a in np.linspace(0,2.28,1001):
        p=(.084,-.187-.10*cos(a),.053+.10*sin(a))
        ik(p,True)
        margin.append(.264+hypot(.245,.056)-hypot(hypot(.3-p[0],.45+p[1])-.02,p[2]+.1402))
    print('IK arc min radial margin mm',min(margin)*1000)
