"""Post-run only. Compare the recorded open physics with the examiner's copy."""
from pathlib import Path
import copy, json, sys
import numpy as np
from live import ROOT, load, mj
from offline import Exam, FINGERS
from goal_harness import logrot

def prepare(path):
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

    from itertools import chain
    events=[]
    judge=Exam(m,events.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,"product_f1"):judge.names[j]=name
    start=meta['end']-len(archive['rows'])
    for i,row in enumerate(chain(prefix, rows[:start-meta['start']]),1):
        d.ctrl[:]=row[m.nq:]
        judge.update(d)
        mj.mj_step(m,d)
        if not np.any(d.eq_active!=m.eq_active0):assert np.array_equal(d.qpos,row[:m.nq])
        if i%25000==0:print('Exam',i,[e['joint'] for e in events])
    assert i==start
    lineage=[v for t,k,v in meta['actions'] if k in ('verified_prefix','verified_continuation')]
    def inspect(path):
        from goal_harness import rotation
        tail=np.load(path)
        led=json.loads(str(tail['summary']))
        assert led['source']==meta['source']
        assert [v for t,k,v in led['actions'] if k in ('verified_prefix','verified_continuation')]==lineage
        a=copy.copy(m)
        b=mj.MjData(a)
        mj.mj_copyData(b,a,d)
        ev=copy.deepcopy(events)
        j=copy.deepcopy(judge,{id(m):a,id(judge.record):ev.append})
        j.record=ev.append
        from experiments.bh03_open_exam import SITES,pose
        alignment=[]
        stats=[]
        buf=np.zeros(6)
        for t,row in enumerate(tail['rows'],start):
            b.ctrl[:]=row[a.nq:]
            j.update(b)
            P=b.body('sense_pad')
            L=b.body('printed_link')
            R=L.xmat.reshape(3,3).T
            err=R@(P.xpos-L.xpos)*1e3-[0,-17.3314,99.4494]
            ang=np.degrees(logrot(R@P.xmat.reshape(3,3)@rotation([-1.88495559215,0,0])))
            support=touch=0.
            for ii,c in enumerate(b.contact):
                x,y=(j.names[g] for g in c.geom)
                if x!='sense_pad':x,y=y,x
                if x!='sense_pad':continue
                mj.mj_contactForce(a,b,ii,buf)
                if y=='printed_link':touch+=buf[0]
                if y in FINGERS:support+=buf[0]
            stats.append([t,*err,*ang,touch,support,b.joint("product_f2_flex").qpos[0]])
            if t%10==0:
                metrics=[t]
                for finger,(parent,offset) in SITES.items():
                    x,Q=pose(b,parent,finger)
                    metrics.extend([np.linalg.norm(x*1000-offset),np.degrees(np.arccos(np.clip((Q.trace()-1)*.5,-1,1)))])
                for i in range(6):
                    metrics.extend([b.joint('turn_'+str(i)).qpos[0],b.joint('feed_'+str(i)).qpos[0]*1000,j.credit[i],j.seconds[i]])
                alignment.append(metrics)
            mj.mj_step(a,b)
        assert t+1==led['end']
        stats=np.array(stats)
        score=np.linalg.norm(stats[:,1:4],axis=1)+.25*np.linalg.norm(stats[:,4:7],axis=1)
        print(path.parent.name,[e['joint'] for e in ev],stats[score.argmin()].round(3),stats[-1].round(3))
        alignment=np.array(alignment)
        print('mount residuals mm and degrees',list(SITES),alignment[-1,:7].round(3),j.bolts)
        np.savez(path.with_name('exam-'+path.name),events=json.dumps(ev),measures=stats,alignment=alignment)
    return inspect
if __name__=='__main__':
    def path(folder):return next((ROOT/'evidence'/folder).glob('06f*.npz'))
    examine=prepare(path(sys.argv[1]))
    for folder in sys.argv[1:]:examine(path(folder))
    for folder in sys.stdin:
        if not folder.strip():break
        examine(path(folder.strip()))
