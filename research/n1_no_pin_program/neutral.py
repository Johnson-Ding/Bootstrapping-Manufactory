"""Free-hand wrist recovery. Resolve redundancy toward a tray-facing posture."""
from whole import BodyIK,logrot
from goal_harness import norm
from nail_model import mj
import numpy as np
class Center(BodyIK):
    def __init__(self,m):
        super().__init__(m,False,'left')
        # Nominal two-arm posture for a high, empty left hand above the tray.
        self.posture=np.array([-.02,.34,-.98,.36,-.04,.17,-.58,1.92,-1.18,-1.89,-1.79,0,-2.79,-.28,-.57,-.42,-.97,-1.31,1.41,.26])
    def waypoint(self,enc):
        d=self.d
        d.qpos[:33]=enc
        cur=enc[self.ids]
        path=self.posture-cur
        step=min(1.,.43/max(np.max(np.abs(path)),1e-6))
        self.target=cur+step*path
        if getattr(self,"tray",False) and step<1:
            for _ in range(12):
                d.qpos[self.ids]=self.target
                self.fk()
                x,R=self.frame(self.right)
                e=max(.462-x[1],0.)
                if e<.0005:break
                mj.mj_jac(self.m,d,self.J[:3],self.J[3:],x,self.right.bodyid[0])
                J=self.J[1,self.ids]
                w=J*np.r_[self.weights,np.zeros(7)]
                self.target=np.clip(self.target+w*min(e,.06)/(w@J+1e-5),self.lo+.001,self.hi-.001)
        d.qpos[self.ids]=self.target
        self.fk()
        x,R=self.frame(self.right)
        return x*1000,logrot(R),step==1.
    def solve(self,enc,control,p,R,edge,preview=False):
        d=self.d
        d.qpos[:33]=enc
        q0=control[self.act].copy()
        d.qpos[self.ids]=self.target if preview else q0
        j=self.ids
        for i in range(22):
            self.fk()
            x,A=self.frame(self.right)
            e=np.r_[p*.001-x,.16*logrot(R@A.T)]
            if i and norm(e)<.00002:break
            mj.mj_jac(self.m,d,self.J[:3],self.J[3:],x,self.right.bodyid[0])
            J=self.J[:,j].copy()
            J[3:]*=.16
            q=d.qpos[j]
            v=self.target-q
            z=v*min(.36,.019/max(1e-7,np.max(abs(v)))) if not i else np.zeros_like(v)
            for _ in range(len(j)):
                dq=z+J.T@np.linalg.solve(J@J.T+2e-5*np.eye(6),e-J@z)
                blocked=((q<=self.lo+1e-7)&(dq<0))|((q>=self.hi-1e-7)&(dq>0))
                if not blocked.any():break
                J[:,blocked]=0
                z[blocked]=0
            d.qpos[j]=np.clip(q+np.clip(dq,-.06,.06),self.lo,self.hi)
        y,_=self.frame(self.left)
        cm=(d.subtree_com[self.base]-d.xpos[self.base])[:2]
        if abs(cm[0])>=.145 or abs(cm[1])>=.095 or norm(x-y)<.18 or y[0]>.69:return q0,np.inf
        return d.qpos[j].copy(),norm(e)
