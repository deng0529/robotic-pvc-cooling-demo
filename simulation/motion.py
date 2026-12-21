from types import SimpleNamespace
from scipy.linalg import expm
import numpy as np
from control.motion import PD,CT,OPEN,inverse,plan


class Bench:
    def __init__(self,task,mode):
        self.task,self.mode,self.robot=task,mode,task.plant
        self.x=self.robot.rest
        self.ideal=self.x
        # Continuous ideal PD with held reference inputs, exact 10 ms flow.
        A=np.zeros((8,8))
        A[:2,2:4]=np.eye(2)
        A[2:4,4:]=np.hstack([np.diag(task.g[k]/task.J) for k in ("pd_P","pd_D")])
        A[2:4,:4]=-A[2:4,4:]
        A[2:4,2:4]-=np.diag(task.model.F.diagonal()/task.J)
        self.flow=expm(.01*A)[:4]
        self.path=np.array([np.r_[self.x,0,0]])
        self.start=0
        self.history=[]
        self.events=[]
        self.status='Ready'
        self.fault=''
        self.arrival=None
        self.xy=self.robot.geometry(self.x)[1]
        self.record()

    def record(self):
        e,p=self.robot.geometry(self.x)
        i=len(self.history)
        self.history.append(SimpleNamespace(time=i/100,state=self.x,ideal=self.ideal,elbow=e,nozzle=p,
            ref=self.path[min(i-self.start,len(self.path)-1)],target=self.xy,status=self.status,
            error=np.linalg.norm(p-self.xy),fault=self.fault,cmd=None))

    def preview(self,xy):
        return plan(self.history[-1].ref,inverse(self.robot,xy,self.x),self.robot,self.task.cfg['ref_rad_s'])

    def move(self,xy):
        if self.fault:raise ValueError('Reset after fault')
        self.path,self.brake=self.preview(xy)
        self.xy=np.array(xy)
        self.start=len(self.history)-1
        self.events.append([self.start,list(xy)])
        self.status='Moving' if self.mode!=OPEN else 'Open-loop'
        self.arrival=self.since=None
        self.history.pop()
        self.record()

    def step(self):
        if self.fault or not self.events:return
        s=self.history[-1]
        t=self.task
        c=t.cfg
        s.cmd,s.applied,s.sat=t.tick(self.mode,self.x,s.ref)
        self.x=self.robot.advance(self.x,s.applied)
        self.ideal=self.flow@np.concatenate((self.ideal,s.ref[:4]))
        k=len(self.history)-self.start
        bad=np.flatnonzero(abs(self.x)>self.robot.bounds)
        if len(bad):
            self.fault=', '.join(f"{['q1 rad','q2 rad','v1 rad/s','v2 rad/s'][i]} = {self.x[i]:.5f}" for i in bad)
        elif self.mode!=OPEN:
            ok=(k>=len(self.path)-1 and max(abs(self.x[2:]))<=c['speed_rad_s'] and
                np.linalg.norm(self.robot.geometry(self.x)[1]-self.xy)<=c['error_m'])
            if not ok:
                self.arrival=self.since=None
                self.status='Moving'
            elif self.since is None:self.since=k
            elif (k-self.since)/100>=c['dwell_s'] and self.arrival is None:
                self.arrival=k/100
                self.status='Settled'
            if k/100>=c['timeout_s'] and self.arrival is None:self.fault='Arrival timeout'
        if self.fault:self.status='Fault'
        self.record()



