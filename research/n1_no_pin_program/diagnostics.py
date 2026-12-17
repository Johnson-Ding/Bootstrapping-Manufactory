"""Sealed trajectories only. Never imported by the policy."""
import json,sys
from pathlib import Path
import numpy as np
from nail_model import load,mj
from goal_harness import logrot
def inspect(label):
    path=next((Path('../evidence')/label).glob('06f-*.npz'))
    data=np.load(path)
    rows=data['rows']
    meta=json.loads(str(data['summary']))
    m=load()
    d=mj.MjData(m)
    begin=meta['end']-len(rows)
    pad=m.geom('sense_face').id
    tip=m.geom('sense_tip').id
    ids=[j for j,b in enumerate(m.geom_bodyid) if m.body(m.body_weldid[b]).name in ('left_f1','left_thumb','left_f2') and (m.geom_contype[j] or m.geom_conaffinity[j])]
    for t,k,g in meta['actions']+[(meta['end'],'decision',dict(phase='end'))]:
        if k!='decision':continue
        d.qpos[:]=rows[max(0,t-begin-1),:m.nq]
        mj.mj_forward(m,d)
        a=d.body('sense_pad')
        gaps=sorted((min(mj.mj_geomDistance(m,d,v,j,.06,None) for v in [pad,tip])*1000,m.geom(j).name) for j in ids)
        print(t,g['phase'],(a.xpos*1000).round(2),np.degrees(logrot(a.xmat.reshape(3,3))).round(2),[(round(v,2),n) for v,n in gaps[:5]])
        if t>=114686:
            R=d.xmat[m.site('left_tcp').bodyid[0]].reshape(3,3)
            print('local',(R.T@(a.xpos-d.site('left_tcp').xpos)*1000).round(2),np.degrees(logrot(R.T@a.xmat.reshape(3,3))).round(2))
            print('contact',set(tuple(m.geom(j).name or m.body(m.geom_bodyid[j]).name for j in c.geom) for c in d.contact if any('left' in m.body(m.geom_bodyid[j]).name for j in c.geom)))
        if g['phase']=='end':
            for n in ('BH_f1','BH_thumb','gear_motor','BH_f2','printed_link','BH_palm'):
                e=d.body(n)
                print(n,(e.xpos*1000).round(3),np.degrees(logrot(e.xmat.reshape(3,3))).round(2))
if __name__=='__main__':inspect(sys.argv[1])
