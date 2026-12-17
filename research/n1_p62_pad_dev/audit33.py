"""Post-run only. Compare the recorded open physics with the examiner's copy."""
from pathlib import Path
import copy, json, sys
import numpy as np
from live import ROOT, load, mj
from offline import Exam, FINGERS
from goal_harness import logrot

def audit(path):
    archive=np.load(path)
    rows=archive['rows']
    meta=json.loads(str(archive['summary']))
    m=load()
    raw=ROOT.parent/'n1_paircheck/runs_v323'/('pair'+meta['tag'][0:2])/('vision' if meta['tag'].endswith('v') else 'fusion25')
    import hashlib
    assert hashlib.sha256((raw/'seal.json').read_bytes()).hexdigest()==meta['source']
    chain=next((v for _,k,v in meta['actions'] if k=='verified_prefix'),None)
    if chain:
        source=ROOT/'evidence'/chain['path']
        assert hashlib.sha256(source.read_bytes()).hexdigest()=='cdf2f46c90754f729ab7f0243f21acf9f70c38bba5ba07f2150d93c975f3b8e7'
        for extra in (v for _,k,v in reversed(meta['actions']) if k=='verified_continuation'):
            piece=ROOT/'evidence'/extra['path']
            assert hashlib.sha256(piece.read_bytes()).hexdigest()==extra['sha']
            rows=np.concatenate([np.load(piece)['rows'][:extra['ms']],rows])
        rows=np.concatenate([np.load(source)['rows'][:chain['ms']],rows])
    assert len(rows)+meta['start']==meta['end']
    prefix=np.memmap(raw/'states.bin','<f8','r',shape=(meta['start'],m.nq+m.nu))
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('home').id)
    mj.mj_forward(m,d)
    jm=copy.copy(m)
    jd=mj.MjData(jm)
    mj.mj_copyData(jd,jm,d)
    events=[]
    judge=Exam(jm,events.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,"product_f1"):judge.names[j]=name
    locks={}
    first=None
    q=[]
    def fit(state):
        a,b=state.body("product_f2"),state.body("printed_link")
        R=a.xmat.reshape(3,3).T
        x=R@(b.xpos-a.xpos)*1e3
        return [np.linalg.norm(x),np.degrees(np.linalg.norm(logrot(R@b.xmat.reshape(3,3)))),*x]
    import itertools
    for t,row in enumerate(itertools.chain(prefix,rows),1):
        jd.ctrl[:]=row[m.nq:]
        judge.update(jd)
        if not locks and np.any(jd.eq_active!=m.eq_active0):
            # Both states were identical through the last step. Copy the state
            # once and return the second branch to its original constraints.
            mj.mj_copyData(d,m,jd)
            d.eq_active[:]=m.eq_active0
        mj.mj_step(jm,jd)
        if not locks and not np.any(jd.eq_active!=m.eq_active0):
            assert np.array_equal(jd.qpos,row[:m.nq])
            continue
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq])
        if t>=87707:
            q.append([t,*fit(d),*fit(jd)])
        if first is None and not np.array_equal(d.qpos,jd.qpos):first=t
        for i in np.flatnonzero(jd.eq_active!=d.eq_active):
            name=m.equality(int(i)).name
            a,b=m.eq_obj1id[i],m.eq_obj2id[i]
            def relative(data):
                A=data.xmat[a].reshape(3,3).T
                return A@(data.xpos[b]-data.xpos[a])*1000,A@data.xmat[b].reshape(3,3)
            x,R=relative(d)
            y,S=relative(jd)
            item=locks.setdefault(name,dict(active_step=t,first_pose=None,peak_mm=0.,peak_deg=0.))
            if item['first_pose'] is None and (not np.array_equal(x,y) or not np.array_equal(R,S)):item['first_pose']=t-1
            item['peak_mm']=max(item['peak_mm'],np.linalg.norm(x-y))
            item['peak_deg']=max(item['peak_deg'],np.degrees(np.linalg.norm(logrot(R@S.T))))
            item['recorded_end']=[*x,*np.degrees(logrot(R))]
            item['exam_end']=[*y,*np.degrees(logrot(S))]
    result=dict(events=events,first_qpos_diff_ms=first,locks=locks,ms=t,source=path.name)
    q=np.asarray(q)
    if len(q):
        for i,side in [(1,"recorded"),(6,"exam")]:
            good=q[(q[:,i]<=.8)&(q[:,i+1]<=2)]
            best=q[(q[:,i]+q[:,i+1]*.4).argmin()]
            result[side]=dict(good_ms=len(good),best=best.tolist(),first_last=good[[0,-1],0].tolist() if len(good) else [])
    print(json.dumps(result))
    np.savez(path.with_name('audit-'+path.name),result=json.dumps(result),alignment=q)
if __name__=='__main__':audit(ROOT/'evidence'/sys.argv[1])
