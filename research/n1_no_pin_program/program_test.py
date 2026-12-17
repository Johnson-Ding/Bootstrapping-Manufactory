"""Measure real pad contact and product motion after the authorized pad installation."""
from chain import ARCH,source,digest
from score_no_pin import load,mj,pose,FINGERS
from goal_harness import rotation,logrot
from experiments.bh03_open_exam import HANDS
import pad_service as service
import sys,numpy as np,json

def audit(label):
    data=np.load(source(label))
    meta=json.loads(str(data['summary']))
    path=source(meta['source'])
    assert digest(path)==meta['parent']
    previous=np.load(path)
    m=load()
    d=mj.MjData(m)
    service.configure(m)
    mj.mj_setState(m,d,previous['state'],mj.mjtState.mjSTATE_INTEGRATION)
    d.ctrl[:]=previous['rows'][-1,m.nq:]
    mj.mj_step(m,d)
    assert round(d.time*1000)==meta['start']
    names=[m.body(m.body_weldid[i]).name for i in m.geom_bodyid]
    A=rotation([service.ANGLE,0,0])
    buf=np.zeros(6)
    series=[]
    events={}
    for row in data['rows']:
        t=round(d.time*1000)
        d.ctrl[:]=row[m.nq:]
        loads=[0.,0.]
        for j,c in enumerate(d.contact):
            a,b=[names[i] for i in c.geom]
            if 'sense_pad' not in (a,b):continue
            other=a if b=='sense_pad' else b
            mj.mj_contactForce(m,d,j,buf)
            for i,k in enumerate(('left','right')):
                if other in HANDS[k]:loads[i]+=buf[0]
        x,Q=pose(d,'printed_link','sense_pad')
        y,S=pose(d,'product_f2','printed_link')
        q=d.joint('product_f2_flex').qpos[0]
        command=d.ctrl[m.actuator('product_f2_flex').id]
        if max(loads)>.25:events.setdefault('touch',t)
        if q>.12 and command>.12:events.setdefault('bend',t)
        if {'touch','bend'}<=events.keys() and abs(q)<.03:events.setdefault('return',t)
        series.append([t,*loads,q,command,np.linalg.norm(x-service.REL)*1000,np.linalg.norm(np.degrees(logrot(A.T@Q))),np.linalg.norm(y)*1000,np.linalg.norm(np.degrees(logrot(S)))])
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq]) and np.array_equal(d.eq_active,service.active(m))
    v=np.array(series)
    summary=dict(evidence=digest(source(label)),intervention=meta['program_install']['ms'],manual_pad_credit=False,
        measured_ms=events,peak_N=float(v[:,1:3].max()),peak_q=float(v[:,3].max()),max_pad_mm_deg=v[:,5:7].max(0).tolist(),
        fields='ms left_N right_N actual_rad commanded_rad pad_mm pad_deg link_mm link_deg'.split(),end=series[-1])
    print(json.dumps(summary))
    np.save(ARCH/label/'program.npy',v)
    (ARCH/label/'program.json').write_text(json.dumps(summary,indent=2))
if __name__=='__main__':audit(sys.argv[1])
