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
    actual=mj.MjData(m)
    from experiments.bh03_open_exam import SITES,pose
    stats=[]
    phases=[]
    for part in [source,*[ROOT/'evidence'/v['path'] for _,k,v in meta['actions'] if k=='verified_continuation'],path]:
        acts=json.loads(str(np.load(part)['summary']))['actions']
        phases.extend([t,v['phase']] for t,k,v in acts if k=='decision')
    bodies=['BH_f2','gear_motor','printed_link','BH_thumb','BH_M3_5','BH_palm','sense_pad']
    def ang(Q):
        return np.degrees(np.arccos(np.clip((np.trace(Q)-1)*.5,-1,1)))
    def contacts(data):
        out=set()
        for c in data.contact:
            x,y=(judge.names[g] for g in c.geom)
            if x in bodies or y in bodies:
                out.add('/'.join(sorted([x,y])))
        return sorted(out)
    observations=[]
    prev=None
    for i,row in enumerate(chain(prefix,rows),1):
        d.ctrl[:]=row[m.nq:]
        judge.update(d)
        mj.mj_step(m,d)
        if not np.any(d.eq_active!=m.eq_active0):assert np.array_equal(d.qpos,row[:m.nq])
        if i%25000==0:print('Exam',i,[e['joint'] for e in events])
        if i<54730 or i%5:continue
        actual.qpos[:]=rows[i-meta["start"]-2,:m.nq]
        mj.mj_kinematics(m,actual)
        info=[i-1]
        for key in bodies:
            a=actual.body(key);b=d.body(key)
            info.extend([np.linalg.norm(a.xpos-b.xpos)*1000,ang(a.xmat.reshape(3,3).T@b.xmat.reshape(3,3)),*a.xpos*1000,*b.xpos*1000])
        for key in ('BH_f2','BH_thumb'):
            carrier,offset=SITES[key]
            for trace in (actual,d):
                x,Q=pose(trace,carrier,key)
                info.extend([np.linalg.norm(1000*x-offset),ang(Q)])
        stats.append(info)
        if i>=182000 and i%10==0:
            mj.mj_fwdPosition(m,actual)
            contact=[contacts(actual),contacts(d)]
            if contact!=prev:
                observations.append([i-1,*contact]);prev=contact
    assert i==meta['end']
    print(i,stats[-1])
    np.savez_compressed(path.with_name('drift-'+path.name),events=json.dumps(events),measures=np.array(stats),contacts=json.dumps(observations),phases=json.dumps(phases),bodies=bodies)
if __name__=='__main__':
    prepare(next((ROOT/'evidence'/sys.argv[1]).glob('06f*.npz')))
