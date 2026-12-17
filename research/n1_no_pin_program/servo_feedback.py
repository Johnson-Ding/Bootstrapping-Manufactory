"""Bounded feedback from hand measurements and controller outputs only."""
from collections import deque
import numpy as np
from goal_harness import logrot

def vec(x):
    return np.asarray(x,dtype=float).round(6).tolist()

class Stream:
    def __init__(self):
        self.recent=deque(maxlen=12)
        self.reset()

    def reset(self):
        self.drive=None
        self.peak=None
        self.count=0

    def control(self,ms,load,v,reference,command,ok):
        # Keep the latest System 0 update, and peaks over the whole interval.
        self.drive=(ms,v,reference,command,ok)
        self.count+=1
        self.peak=np.array(load) if self.peak is None else np.maximum(self.peak,load)

    def sample(self,ms,seq,move,servo,hand,result):
        g=move.goal
        ep,er,ef=servo.errors(hand)
        prev=next((r for r in reversed(self.recent) if r['seq']==seq and r['ms']<ms),None)
        row=dict(ms=ms,seq=seq,side=g.side,phase=move.phase,result=result,
                 goal_mm=vec(g.xyz),actual_mm=vec(hand.xyz),error_mm=vec(ep),
                 goal_rot_rad=vec(g.rot),actual_rot_rad=vec(logrot(hand.R)),error_rot_rad=vec(er),
                 goal_flex_rad=vec(g.grip),flex_rad=vec(hand.flex),error_flex_rad=vec(ef),
                 load_N=vec(hand.load),correction_scale=float(servo.correction),
                 load_delta_N=vec(hand.load-prev['load_N']) if prev else None,
                 delta_ms=ms-prev['ms'] if prev else None,updates=self.count)
        if self.drive is not None:
            tick,v,f,cmd,ok=self.drive
            row.update(control_ms=tick,residual=vec(v),reference_rad=vec(f),
                       peak_N=vec(self.peak if self.peak is not None else hand.load),
                       command_rad=vec(cmd),trim_rad=vec(np.subtract(cmd,f)),control_ok=bool(ok))
        self.recent.append(row)
        self.peak=None
        self.count=0
        return row

    def packet(self,ms):
        rows=[r for r in self.recent if r['ms']<=ms]
        return dict(as_of_ms=ms,order=['f1','f2','thumb'],errors='target minus measured; rotation in world frame',
                    series=rows)
