"""Independent diagnostic only. Evaluate copied controls after execution."""
import copy
import numpy as np
from nail_model import mj,FINGERS
from offline import Exam
from goal_harness import logrot

def score(m,start,rows):
    # Model and integration state private to scoring.
    private=copy.copy(m)
    d=mj.MjData(private)
    mj.mj_copyData(d,private,start)
    m=private
    events=[]
    ex=Exam(m,events.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,"product_f1"): ex.names[j]=name
    blade=m.geom('blade').id
    link=m.body("printed_link").id
    ids=np.where(m.geom_bodyid==link)[0]
    ids=ids[(m.geom_contype[ids]|m.geom_conaffinity[ids])!=0]
    base=m.body('base').id
    tool=m.body('scraper').id
    names=[m.geom(i).name or ex.names[i] for i in range(m.ngeom)]
    arms=[1 if 'right' in n else 2 if 'left' in n else 0 for n in ex.names]
    rack=[n.startswith('x1c_') or n=='glass' for n in names]
    contacts={}
    stats=[]
    buf=np.zeros(6)
    first_lock=diverged=None
    left_support=[]
    ex.last=d.xpos[link].copy()
    for row in rows:
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        if first_lock is None:assert np.array_equal(d.qpos,row[:m.nq])
        elif diverged is None and not np.array_equal(d.qpos,row[:m.nq]):
            diverged=round(d.time*1000)
        ex.update(d)
        now=round(d.time*1000)
        if first_lock is None and not np.array_equal(start.eq_active,d.eq_active):
            first_lock=now
        bank=np.zeros(3)
        R=d.body('scraper').xmat.reshape(3,3)
        h=d.xmat[m.site('right_tcp').bodyid[0]].reshape(3,3)
        w=d.site('right_tcp').xpos
        u=h.T@(d.xpos[tool]-w)*1000
        A=h.T@R
        if not stats:
            u0,A0=u,A
        touch=0.
        grip=np.zeros(3)
        for j,c in enumerate(d.contact):
            g,k=c.geom
            a,b=ex.names[g],ex.names[k]
            if b=='scraper':g,k,a,b=k,g,b,a
            left_print='printed_link' in (a,b) and 2 in (arms[g],arms[k])
            if a!='scraper' and not left_print and not (('bench' in (names[g],names[k]) and any('torso' in v for v in (a,b))) or (rack[g] and arms[k]) or (rack[k] and arms[g]) or (arms[k]*arms[g]==2)):continue
            mj.mj_contactForce(m,d,j,buf)
            if left_print:
                finger=b if a=='printed_link' else a
                if finger in ('left_f1','left_f2','left_thumb'):bank[('left_f1','left_f2','left_thumb').index(finger)]+=buf[0]
            if a=='scraper' and b in ('right_f1','right_f2','right_thumb'):
                grip[('right_f1','right_f2','right_thumb').index(b)]+=buf[0]
                continue
            if buf[0]>.01:
                key=' '.join([m.geom(g).name or a,m.geom(k).name or b])
                item=contacts.setdefault(key,[now,now,0.,0])
                item[1:]=now,round(max(item[2],float(buf[0])),4),item[3]+1
            if g==blade and b=='printed_link':touch+=buf[0]
        left_support.append([now,*bank,d.xpos[link,0]*1000])
        if not stats or now%5==0 or touch:
            gap=min(mj.mj_geomDistance(m,d,blade,int(k),1,None)*1000 for k in ids)
        else: gap=stats[-1][1]
        edge=d.xpos[tool]*1000+R@[236,25,-67]
        rel=edge-d.xpos[link]*1000
        lip=d.geom('return_lip').xpos[2]*1000-abs(R[2])@[3,21,8]-1000*(d.geom('x1c_pei_256').xpos[2]+.0015)
        q=d.qpos[3:16]
        lo,hi=m.jnt_range[3:16].T
        stats.append([now,gap,touch,grip[2]>.1 and sum(grip[:2])>.1,np.linalg.norm(u-u0),np.degrees(np.linalg.norm(logrot(A@A0.T))),lip,*rel,*np.degrees(logrot(R)),*q,*((d.subtree_com[base]-d.xpos[base])[:2]*1000),min(np.minimum(q-lo,hi-q)),*u,*logrot(A),ex.travel*1000])
    a=np.asarray(stats)
    ls=np.asarray(left_support)
    paired=a[a[:,3]>0]
    if not len(paired):paired=a[:1]
    summary=dict(lock_ms=first_lock,diverged_ms=diverged,left_supported_ms=int(sum(ls[:,1:4].sum(1)>.25)),supported_min_x_mm=float(ls[ls[:,1:4].sum(1)>.25,4].min(initial=np.inf)) if (ls[:,1:4].sum(1)>.25).any() else None,left_opposed_ms=int(sum((ls[:,1:3].sum(1)>.1)&(ls[:,3]>.1))),link_end_mm=(1000*d.xpos[link]).tolist(),events=events,contacts=contacts,gap_mm=a[:,1].min(),blade_ms=int(sum(a[:,2]>.01)),opposed=float(a[:,3].mean()),slip_mm=paired[:,4].max(),slip_deg=paired[:,5].max(),lip_min_mm=a[:,6].min(),side_entry_ms=int(sum((a[:,7]>12.5)&(a[:,9]<121)&(a[:,9]>36)&(abs(a[:,8])<75))),travel_mm=ex.travel*1000,peak_mm=a[:,-1].max(),margin=a[:,28].min(),com_peak_mm=abs(a[:,26:28]).max(0).tolist(),torso_delta=np.ptp(a[:,13:19],0).round(4).tolist(),attitude_deg=a[-1,10:13].round(2).tolist())
    return summary,a
