"""Sealed trajectory contact and placement diagnostics only."""
from pathlib import Path
import sys,json
import numpy as np
from nail_model import load,mj
from goal_harness import logrot
from score_no_pin import pose
def inspect(label):
    path=Path(__file__).resolve().parent/'evidence'/label/'segment.npz'
    data=np.load(path)
    meta=json.loads(str(data['summary']))
    m=load()
    d=mj.MjData(m)
    rows=data['rows']
    start=meta['start']
    def show(t,phase):
        if not start<t<=meta['end']:return
        d.qpos[:]=rows[t-start-1,:m.nq]
        mj.mj_forward(m,d)
        b=d.body('BH_M3_4')
        left=d.site('left_tcp')
        L=d.xmat[m.site('left_tcp').bodyid[0]].reshape(3,3)
        x,A=pose(d,'BH_thumb','BH_M3_4')
        y,B=pose(d,'product_rotor','BH_thumb')
        contact=set()
        for c in d.contact:
            names=[m.body(m.body_weldid[m.geom_bodyid[i]]).name for i in c.geom]
            if any(n.startswith(('left','right','spindle')) for n in names) and 'power_driver' not in names:
                contact.add(tuple(m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in c.geom))
        print(t,phase,'local', (L.T@(b.xpos-left.xpos)*1000).round(2),'err',(1000*x-[19.5,14,0]).round(2),'tilt',np.degrees(logrot(A)).round(2),'M3',round(d.joint('turn_4').qpos[0],4),'base',(1000*y+[0,36,0]).round(2),'turn5',round(d.joint('turn_5').qpos[0],3),'contact',contact)
        a=d.body('power_driver')
        R=d.xmat[m.site('right_tcp').bodyid[0]].reshape(3,3)
        print('tool local',(1000*R.T@(a.xpos-d.site('right_tcp').xpos)).round(2),logrot(R.T@a.xmat.reshape(3,3)).round(4),'tip',(1000*pose(d,'screw_4','spindle')[0]-136*pose(d,'screw_4','spindle')[1][:,2]).round(2))
    if len(sys.argv)>2:
        for t in range(start+1,meta['end'],int(sys.argv[2])):show(t,'at')
    else:
        for t,k,g in meta['actions']:
            if k=='decision':show(t,g['phase'])
    show(meta['end'],'end')
if __name__=='__main__':inspect(sys.argv[1])
