"""A short sensor and actuator history. No simulator or scorer is exposed."""
from collections import deque
import numpy as np
from goal_harness import logrot

def vec(v):
    return np.asarray(v,dtype=float).round(5).tolist()

class History:
    def __init__(self,mode):
        self.tactile=mode=='fusion25'
        self.results=deque(maxlen=3)
        self.active=None

    def start(self,t,phase,g,s):
        self.active=dict(start_ms=t,phase=phase,side=g.side,goal_mm=vec(g.xyz),
                         goal_rotvec=vec(g.rot),goal_flex=vec(g.grip))
        self.recent=deque(maxlen=4)
        self.reference=None
        self.active['initial']=self.measure(t,g,s)

    def control(self,t,frame,p,r,f,residual,cmd,gain,ok):
        self.reference=(t,frame,p,r,f,residual,cmd,gain,ok)

    def measure(self,t,g,s):
        a=dict(ms=t,actual_mm=vec(s.xyz),remaining_mm=vec(g.xyz-s.xyz),
               remaining_rotvec=vec(logrot(self.rotation(g)@s.R.T)),flex=vec(s.flex))
        if self.tactile:a['pad_N']=vec(s.load)
        if self.reference is not None:
            u,image,p,r,f,residual,cmd,gain,ok=self.reference
            a.update(command_ms=u,image_ms=image,ref_minus_actual_mm=vec(p-s.xyz),
                     ref_rotation_error=vec(logrot(r@s.R.T)),gain=round(gain,4),
                     residual=vec(residual),flex_setpoint=vec(f),
                     trim=vec(cmd-f),ik_ok=bool(ok))
        return a

    @staticmethod
    def rotation(g):
        from goal_harness import rotation
        return rotation(g.rot)

    def sample(self,t,g,s,result=None):
        if self.active is None:return
        if self.recent and self.recent[-1]['ms']==t:self.recent.pop()
        self.recent.append(self.measure(t,g,s))
        if result is None:return
        a=self.active
        a.update(end_ms=t,result=result,samples=list(self.recent))
        if self.tactile:a['pad_delta_N']=vec(s.load-a['initial']['pad_N'])
        self.results.append(a)
        self.active=None
        return a

    def packet(self):
        return dict(source='System0',tactile=self.tactile,completed=list(self.results))
