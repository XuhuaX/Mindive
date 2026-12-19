from pathlib import Path
import xml.etree.ElementTree as ET
import math
root=Path(__file__).parent
urdf=ET.parse(root/'x5/X5A.urdf')
def robot():
    mesh=''
    arms=''
    motors=''
    for side,x in [('L',-.3),('R',.3)]:
        arms+=f'<body name="{side}base" pos="{x} -.45 0" euler="0 0 1.57079633">'
        for i in range(9):
            name=f'link{i}' if i else 'base_link'
            if side=='L': mesh+=f'<mesh name="{name}" file="x5/meshes/{name}.STL"/>'
            if i:
                j=urdf.find(f'joint[@name="joint{i}"]')
                o=j.find('origin')
                axis=j.find('axis').get('xyz')
                kind='hinge' if i<7 else 'slide'
                lim=j.find('limit')
                bounds=lim.get('lower')+' '+lim.get('upper')
                arms+=f"""<body name="{side}{i}" gravcomp="1" pos="{o.get('xyz')}" euler="{o.get('rpy')}">
<joint name="{side}{i}" type="{kind}" axis="{axis}" range="{bounds}" armature=".01"/>"""
                inertia=urdf.find(f'link[@name="{name}"]/inertial')
                diag=' '.join(inertia.find('inertia').get(k) for k in ['ixx','iyy','izz'])
                arms+=f"""<inertial pos="{inertia.find('origin').get('xyz')}" mass="{inertia.find('mass').get('value')}" diaginertia="{diag}"/>"""
                motors+=f'<position joint="{side}{i}" kp="{4400 if i<7 else 2300}" kv="{40 if i<7 else 100}" forcerange="-100 100" ctrlrange="{bounds}"/>'
            col='.13 .16 .19' if i in (0,1,4,6,7,8) else '.80 .82 .84'
            arms+=f'<geom type="mesh" mesh="{name}" rgba="{col} 1" contype="0" conaffinity="0"/>'
            if i in (7,8):
                sign=1 if i==7 else -1
                arms+=f'<geom name="{side}pad{i}" type="box" size=".014 .002 .007" pos=".057 {-sign*.0225} 0" friction="1.5 .004 .001" condim="6" priority="1" solref=".004 1" contype="2" conaffinity="1"/></body>'
            elif i:
                arms+=f'<geom type="mesh" mesh="{name}" rgba="0 0 0 0" contype="2" conaffinity="1"/>'
        arms+='</body>'*7
    return '<asset>'+mesh+'</asset>',arms,'<actuator>'+motors+'</actuator>'

slots=[(.115+x,y) for y in (.047,-.047) for x in (-.038,.038)]

def vec(a): return ' '.join('%g'%v for v in a)
def build():
    assets,arms,act=robot()
    s=['''<mujoco model="Fill egg holder">
<compiler angle="radian" balanceinertia="true"/>
<option timestep=".002" cone="elliptic" integrator="implicitfast" impratio="10" iterations="60"/>
<visual><global offwidth="960" offheight="640"/><quality shadowsize="1024" offsamples="2"/></visual>
<default><geom solref=".005 1" friction=".8 .003 .001" condim="4"/></default>
<worldbody>
<light pos="-.3 -.4 .8" dir=".3 .4 -1" directional="true"/>
<camera name="overview" pos="0 -1.13 .91" xyaxes="1 0 0 0 .68 .733" fovy="38"/>
''']
    def g(p,r,c,k='box',extra='',vis=False):
        v='contype="0" conaffinity="0" mass="0"' if vis else ''
        s.append(f'<geom type="{k}" pos="{vec(p)}" size="{vec(r)}" rgba="{c} 1" {extra} {v}/>')
    teal='.16 .48 .46'
    gold='.93 .49 .12'
    dark='.08 .14 .20'
    g((0,0,-.02),(.8,.8,.02),'.28 .35 .41')
    s.append('<body name="objects" pos="-.155 -.285 0">')
    g((.115,0,.004),(.08,.098,.004),teal,extra='name="floor"')
    for i in [-1,1]:
        g((.115+i*.078,0,.029),(.002,.098,.021),teal)
        g((.115,i*.096,.029),(.076,.002,.021),teal)
    g((.115,0,.02),(.002,.094,.012),teal)
    g((.115,0,.02),(.076,.002,.012),teal)
    g((-.115,0,.004),(.093,.105,.004),'.59 .32 .13')
    for a,b,n in [((.093,0),(0,.105),16),((0,.105),(.093,0),19)]:
        for sign in [-1,1]:
            def point(t,z,d=0):
                return (-.115+sign*a[0]*(1+d)+t*b[0],sign*a[1]*(1+d)+t*b[1],z)
            g(point(0,.03),(.002+b[0],.002+b[1],.024),'.5 .24 .09')
            def cane(p,q,r,c):
                g((0,0,0),(r,),c,'capsule',f'fromto="{vec(p+q)}"',True)
            for j in range(n+1):
                t=2*j/n-1
                cane(point(t,.006,.025),point(t,.054,.025),.0021,'.72 .43 .19')
            for j in range(9):
                z=.009+j*.0055
                for h in range(n):
                    d=.05 if (h+j)%2 else .008
                    cane(point(2*h/n-1,z,d),point(2*(h+1)/n-1,z,.058-d),.0024,'.86 .58 .29' if j%2 else '.75 .45 .19')
            cane(point(-1,.056),point(1,.056),.0035,'.92 .65 .35')
    s.append('<body name="lid" pos=".115 .098 .053" axisangle="-1 0 0 2.28"><joint name="hinge" ref="2.28" axis="-1 0 0" range="0 2.28" damping=".006" solreflimit=".005 1"/>')
    g((0,-.098,0),(.08,.098,.003),'.30 .68 .61',extra='mass=".09" name="panel"')
    for y in [-.18,-.015]:
        g((0,y,-.0005),(.071,.002,.003),teal,vis=True)
    g((.101,-.10,0),(.022,.004,.003),dark)
    g((.124,-.10,0),(.008,),gold,'sphere','name="knob"')
    s.append('<site name="handle" pos=".104 -.174 0" size=".001"/></body>')
    s.append('</body>')
    for i,(x,y) in enumerate(slots):
        s.append(f'<body name="egg{i}" pos="{x-.385} {y-.285} .029"><freejoint/>')
        g((0,0,0),(.027,.02,.02),['.99 .89 .73','.91 .66 .44','.97 .79 .57','1 .94 .81'][i],'ellipsoid',f'mass=".058" name="shell{i}" condim="6"')
        s.append('</body>')
    s.append(arms+'</worldbody>'+act+'</mujoco>')
    (root/'scene.xml').write_text('\n'.join(s).replace('<worldbody>',assets+'<worldbody>'))
if __name__=='__main__': build()
