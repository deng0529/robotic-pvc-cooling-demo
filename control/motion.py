import json
import numpy as np

from models.robot import Robot,ROOT,DEFAULT

CFG=json.loads((ROOT/'configs/motion.json').read_text())
PD,CT,OPEN='Independent PD','Computed Torque','Open-loop'


def inverse(r,xy,x):
    a,b=r.L
    c=(np.dot(xy,xy)-a*a-b*b)/(2*a*b)
    if not abs(c)<=1+1e-12:
        raise ValueError('Outside geometric reach')
    valid=[]
    for w in np.array([-1,1])*np.arccos(np.clip(c,-1,1)):
        q=np.arctan2(*xy[::-1])-np.arctan2(b*np.sin(w),a+b*np.cos(w))
        if a==b and not np.any(xy): q=x[0]
        for shift in [0,2*np.pi,-2*np.pi]:
            p=np.array([q+shift,w])
            if np.all(abs(p)<=r.limits+1e-12):
                valid.append(np.clip(p,-r.limits,r.limits))
    if not valid: raise ValueError('Both branches violate joint limits')
    return min(valid,key=lambda p:np.linalg.norm(p-x[:2]))


def plan(ref,goal,r,speed):
    q,v=ref[:2],ref[2:4]
    brake=np.empty((0,6))
    if np.any(v):
        i=v!=0
        margin=r.limits-np.sign(v)*q
        n=int(min(.5,min(2*margin[i]/abs(v[i])))*100)
        if not n: raise ValueError('Wait for reference to stop')
        t=n/100
        u=np.arange(n)[:,None]/n
        brake=np.hstack((q+t*v*(u-u**3+.5*u**4),v*(1-3*u**2+2*u**3),v*(-6*u+6*u*u)/t))
        q=q+t*v/2
    d=goal-q
    n=int(np.ceil(100*max(1,1.875*max(abs(d))/speed)))
    t=n/100
    u=np.arange(n+1)[:,None]/n
    path=np.vstack((brake,np.hstack((q+d*u**3*(10-15*u+6*u*u),30*d*u*u*(1-u)**2/t,60*d*u*(1-u)*(1-2*u)/t**2))))
    if np.any(abs(path[:,:2])>r.limits+1e-10) or abs(path[:,2:4]).max()>1+1e-10:
        raise ValueError('Path exceeds limits')
    return path,len(brake)


class Task:
    def __init__(self,c=CFG,base=DEFAULT):
        self.cfg=c
        self.model=m=Robot(dict(base,dt_s=.01))
        for k,l,h in [('omega',.1,100),('zeta',.01,10),('mass2_factor',.2,5),('friction_factor',0,5),('ref_rad_s',.05,1),('error_m',1e-6,.1),('speed_rad_s',.0001,1),('dwell_s',.01,10),('timeout_s',.01,60)]:
            if not l<=c[k]<=h: raise ValueError(f'{k} range {l} to {h}')
        if len(c['open_Nm'])!=2 or not np.all(np.abs(c['open_Nm'])<=10): raise ValueError('Two inputs within ±10 Nm required')
        self.plant=Robot(dict(m.config,mass_kg=(np.array(base['mass_kg'])*[1,c['mass2_factor']]).tolist(),friction_Nm_s_rad=(m.F.diagonal()*c['friction_factor']).tolist()))
        self.J=m.mass(m.rest).diagonal()
        p=c['omega']**2
        d=2*c['omega']*c['zeta']
        self.design=dict(pd_P=self.J*p,pd_D=self.J*d-m.F.diagonal(),acc_P=np.ones(2)*p,acc_D=np.ones(2)*d)
        self.g={}
        for k,a in self.design.items():
            v=np.array(c[k]) if c[k] else a
            if v.shape!=(2,) or not np.all((v>0)&(v<=100000)): raise ValueError(k+' needs two positive gains ≤100000')
            self.g[k]=v
        self.poles=[np.roots(row) for row in zip(self.J,self.g['pd_D']+m.F.diagonal(),self.g['pd_P'])]

    def command(self,mode,x,ref):
        g=self.g
        e=ref[:4]-x
        if mode==OPEN:return np.array(self.cfg['open_Nm'])
        if mode==PD:return g['pd_P']*e[:2]+g['pd_D']*e[2:]
        acc=ref[4:]+g['acc_P']*e[:2]+g['acc_D']*e[2:]
        m=self.model
        u,v=x[2:]
        bias=m.b*np.sin(x[1])*np.array([-2*u*v-v*v,u*u])+m.F@x[2:]
        return m.mass(x)@acc+bias

    def tick(self,mode,x,ref):
        cmd=self.command(mode,x,ref)
        applied=np.clip(cmd,-10,10)
        return cmd,applied,cmd!=applied


