"""Minimum integrated squared Cartesian jerk with fixed passage times."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Point:
    xyz: tuple
    seconds: float
    action: str

    @property
    def pos(self):
        return np.array(self.xyz)/1000


def parse(text,minimum=2):
    points=[]
    for line in text.splitlines():
        cols=line.replace(',',' ').split()
        if not cols:
            continue
        if len(cols) not in (4,5):
            raise ValueError('Use X Y Z seconds [pass/close/open/stop]')
        x,y,z,t=map(float,cols[:4])
        action=cols[4].lower() if len(cols)==5 else 'pass'
        if action not in ('pass','close','open','stop'):
            raise ValueError('Unknown action: '+action)
        if not np.isfinite([x,y,z,t]).all() or not .2<=t<=10:
            raise ValueError('Finite XYZ, segment time 0.2 to 10 s required')
        points.append(Point((x,y,z),t,action))
    if not minimum<=len(points)<=64:
        raise ValueError('Submit the full plan (2 to 64 rows).')
    return points


def coeff(left,right,T):
    p,v,a=left
    b=v*T
    c=a*T*T/2
    h=right[0]-p-b-c
    r=right[1]*T-b-2*c
    s=right[2]*T*T-2*c
    return np.array([p,b,c,10*h-4*r+.5*s,-15*h+7*r-s,6*h-3*r+.5*s])


class Piece:
    def __init__(self,left,right,T):
        self.c=coeff(left,right,T)
        self.T=T
        self.goal=right[0].copy()

    def at(self,t):
        u=t/self.T
        a,b,c,d,e,f=self.c
        return (a+u*(b+u*(c+u*(d+u*(e+u*f)))),
                (b+u*(2*c+u*(3*d+u*(4*e+u*5*f))))/self.T,
                (2*c+u*(6*d+u*(12*e+u*20*f)))/self.T**2)


def optimize(state,points,dt,remaining=None):
    n=len(points)
    times=np.array([round(p.seconds/dt)*dt for p in points])
    if remaining is not None:
        times[0]=remaining
    nodes=np.zeros((3*(n+1),3))
    nodes[:3]=state
    nodes[3::3]=[p.pos for p in points]
    free=[3*i+j for i,p in enumerate(points[:-1],1) if p.action=='pass' for j in (1,2)]
    # Three Gauss samples integrate the square of each quadratic jerk exactly.
    u=np.array([.5-np.sqrt(.15),.5,.5+np.sqrt(.15)])
    weights=np.sqrt(np.array([5,8,5])/18)
    D=np.column_stack([6+0*u,24*u,60*u*u])*weights[:,None]
    A=np.zeros((3*n,len(nodes)))
    eye=np.eye(6)
    for i,T in enumerate(times):
        A[3*i:3*i+3,3*i:3*i+6]=D@coeff(eye[:3],eye[3:],T)[3:]/T**2.5
    if free:
        nodes[free]=np.linalg.lstsq(A[:,free],-A@nodes,rcond=None)[0]
    pieces=[]
    for i,T in enumerate(times):
        piece=Piece(nodes[3*i:3*i+3],nodes[3*i+3:3*i+6],T)
        grid=np.linspace(0,1,41)[:,None]
        v=grid**np.arange(5)@(piece.c[1:]*np.arange(1,6)[:,None])/T
        if np.linalg.norm(v,axis=1).max()>1.2:
            raise ValueError('Path exceeds 1.2 m/s. Increase time or reduce edit.')
        pieces.append(piece)
    return pieces
