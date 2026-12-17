"""Two measured wrists with a common torso. Robot kinematics only."""
from goal_harness import rotation
from whole import BodyIK,logrot,norm,mj
import numpy as np

class PairedIK(BodyIK):
    def __init__(self,m,side,other):
        super().__init__(m,False,side)
        # Preserve the incoming passive target so reaction forces may be held.
        self.passive=other
        self.W=np.r_[self.weights,np.ones(7)]
    def solve(self,enc,control,p,R,edge,preview=False):
        if preview and getattr(self,'staged',False):
            self.d.qpos[:33]=enc
            self.d.qpos[self.ids]=control[self.act]
            self.fk()
            zero,A=self.frame(self.right)
            zero=zero*1000
            A=A.copy()
            tilt=logrot(R@A.T)
            count=max(1,int(np.ceil(max(norm(tilt)/.11,norm(p-zero)/25))))
            work=control.copy()
            # Follow one continuous IK branch through the whole reach.
            for u in np.linspace(1/count,1,count):
                q,err=self.solve(enc,work,zero+u*(p-zero),rotation(u*tilt)@A,edge)
                if err>.00045:break
                work[self.act]=q
            return q,err
        self.failure=None
        d,m=self.d,self.m
        d.qpos[:33]=enc
        d.qpos[self.ids]=control[self.act]
        def wrist(site,goal,B):
            x,A=self.frame(site)
            e=np.r_[goal*.001-x,.16*logrot(B@A.T)]
            mj.mj_jac(m,d,self.J[:3],self.J[3:],x,site.bodyid[0])
            J=self.J[:,self.ids].copy()
            J[3:]*=.16
            return e,J
        for i in range(100 if preview else 18):
            self.fk()
            a,A=wrist(self.right,p,R)
            b,B=wrist(self.left,*self.passive)
            cm=(d.subtree_com[self.base]-d.xpos[self.base])[:2]
            err=max(norm(a),norm(b))
            if err<.000018:break
            mj.mj_jacSubtreeCom(m,d,self.J[:3],self.base)
            J=np.vstack((A,B,self.J[:2,self.ids]))
            z=np.r_[a,b,np.clip(cm,[-.131,-.080],[.131,.080])-cm]
            q=d.qpos[self.ids]
            for _ in range(len(q)):
                W=J.T*self.W[:,None]
                dq=W@np.linalg.solve(J@W+2e-5*np.eye(len(z)),z)
                blocked=((q<=self.lo+.001)&(dq<0))|((q>=self.hi-.001)&(dq>0))
                if not blocked.any():break
                J[:,blocked]=0.
            d.qpos[self.ids]=np.clip(q+np.clip(dq,-.06,.06),self.lo+.001,self.hi-.001)
        if abs(cm[0])>=.145 or abs(cm[1])>=.095 or norm(p-self.passive[0])<getattr(self,'clearance',180.):
            self.failure=dict(reason='support reserve' if abs(cm[0])>=.145 or abs(cm[1])>=.095 else 'paired wrist clearance',com_mm=(cm*1000).round(2).tolist(),support_mm=[145,95])
            err=np.inf
        elif err>.00045:
            self.failure=dict(reason='paired pose residual',residual_mm=float(err*1000),limit_mm=.45)
        return d.qpos[self.ids].copy(),err
