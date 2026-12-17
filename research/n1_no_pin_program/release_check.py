"""Sealed force and displacement evidence, no dependencies on live policy state."""
import sys,json
import numpy as np
from chain import history,digest,ARCH
from score_no_pin import Measurements,load,mj,FINGERS,pose
from goal_harness import rotation,logrot

def audit(label):
    files=history(label)
    cut=next(i for i,f in enumerate(files) if f.parent.name=='w06')
    snapshot=np.load(files[cut])
    m=load()
    d=mj.MjData(m)
    mj.mj_setState(m,d,snapshot['state'],mj.mjtState.mjSTATE_INTEGRATION)
    row=snapshot['rows'][-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(d.qpos,row[:m.nq])
    names=[m.body(m.body_weldid[j]).name for j in m.geom_bodyid]
    A=rotation([np.radians(108),0,0])
    buf=np.zeros(6)
    series=[];acts=[]
    pad='sense_pad';link='printed_link'
    def measure():
        x,R=pose(d,link,pad)
        y,Q=pose(d,'product_f2',link)
        force=np.zeros(4)
        other=set()
        for i,c in enumerate(d.contact):
            a,b=[names[g] for g in c.geom]
            if not any(p in (a,b) for p in (pad,link)):continue
            mj.mj_contactForce(m,d,i,buf)
            if buf[0]<=0:continue
            if pad in (a,b):
                part=b if a==pad else a
                if part==link:force[0]+=buf[0]
                elif part.startswith(('left','right')):force[1]+=buf[0]
                else:other.add(part)
            elif link in (a,b):
                part=b if a==link else a
                if part.startswith(('left','right')):force[2]+=buf[0]
                if part in ('gear_motor','product_f2'):force[3]+=buf[0]
        series.append([round(d.time*1000),np.linalg.norm(x*1e3-[0,-17.3314,99.4494]),np.linalg.norm(np.degrees(logrot(A.T@R))),
            np.linalg.norm(y*1000),np.linalg.norm(np.degrees(logrot(Q))),*force,d.joint('product_f2_flex').qpos[0],
            np.degrees(logrot(d.body(link).xmat.reshape(3,3)))[0],*d.body(pad).xpos*1e3])
        return sorted(other)
    for path in files[cut+1:]:
        src=np.load(path);meta=json.loads(str(src['summary']))
        decisions={t:g['phase'] for t,k,g in meta['actions'] if k=='decision'}
        for row in src['rows']:
            d.ctrl[:]=row[m.nq:];other=measure();t=series[-1][0]
            if t in decisions:acts.append([t,decisions[t]])
            mj.mj_step(m,d)
            assert np.array_equal(row[:m.nq],d.qpos) and np.array_equal(d.eq_active,m.eq_active0)
    other=measure();v=np.array(series)
    release=next(t for t,k in acts if k.endswith('light'))
    start=next(t for t,k in acts if k.endswith('free'))
    bend=next(t for t,k in acts if k.endswith('inspect'))
    held=v[(v[:,0]>=start)&(v[:,0]<bend)]
    after=v[v[:,0]>=release]
    idx=[(int(t),phase,series[int(t-v[0,0])]) for t,phase in acts]
    result=dict(source=digest(path),label=label,columns='ms pad_mm pad_deg link_mm link_deg pad_link_N pad_hand_N link_hand_N link_base_N q_rad link_rx_deg pad_world_xyz_mm'.split(),
        decisions=idx,first_loss_ms=int(after[after[:,5]==0][0,0]),last_pad_link_ms=int(after[after[:,5]>0][-1,0]),
        hold_ms=len(held),hold_min=held.min(0).tolist(),hold_max=held.max(0).tolist(),before_bend=held[-1].tolist(),end=series[-1],
        bend_peak_rad=float(v[v[:,0]>=bend,9].max()),end_pad_other=other)
    np.save(ARCH/label/'release.npy',v)
    (ARCH/label/'release.json').write_text(json.dumps(result,indent=2))
    print(label,'last',result['last_pad_link_ms'],'free',len(held),'hands',held[:,6:8].max(0),'before',held[-1,:11].round(4),'end',v[-1,:11].round(4),other)
if __name__=='__main__':audit(sys.argv[1])
