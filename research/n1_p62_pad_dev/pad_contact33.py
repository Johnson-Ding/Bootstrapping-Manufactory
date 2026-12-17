"""No-weld physical measurements on completed development branches only."""
import hashlib,json,sys
from pathlib import Path
from live import ROOT,load,mj,np
from offline import Exam,FINGERS
from experiments.bh03_open_exam import fits,pin_fits,pose

def inspect(path):
    saved=np.load(path)
    metadata=json.loads(str(saved['summary']))
    orig=next(v for t,k,v in reversed(metadata['actions']) if k=='verified_continuation')
    prior=ROOT/'evidence'/orig['path']
    assert hashlib.sha256(prior.read_bytes()).hexdigest()==orig['sha']
    data=np.load(ROOT/'evidence'/(prior.stem+'.resume.npz'))
    m=load()
    d=mj.MjData(m)
    mj.mj_setState(m,d,data['state'],mj.mjtState.mjSTATE_INTEGRATION)
    judge=Exam(m,lambda e:None)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):
            judge.names[j]=name
    row=np.load(prior)['rows'][orig['ms']-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(d.qpos,row[:m.nq])
    stats=[]
    streak=best=0
    buf=np.zeros(6)
    for row in saved['rows']:
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq])
        if d.time<metadata['end']*.001-18: continue
        t=round(d.time*1000)-1
        from goal_harness import rotation,logrot
        p,Q=pose(d,'printed_link','sense_pad')
        delta=p*1e3-[0,-17.3314,99.4494]
        err=np.degrees(logrot(Q@rotation([-1.88495559215,0.,0.])))
        force={'left':0.,'right':0.}
        normal=0.
        for i,c in enumerate(d.contact):
            a,b=[judge.names[j] for j in c.geom]
            if b=='sense_pad':a,b=b,a
            if a!='sense_pad':continue
            mj.mj_contactForce(m,d,i,buf)
            if b=='printed_link':normal+=buf[0]
            if b in FINGERS:force[b.split('_')[0]]+=buf[0]
        pressure=max(force.values())
        fit=fits(d,'printed_link','sense_pad',[0,-17.3314,99.4494],1.2,4.,rotation([1.88495559215,0.,0.]))
        streak=streak+1 if fit and pressure>.25 and normal>.1 else 0
        best=max(streak,best)
        stats.append([t,*delta,*err,normal,pressure,streak])
    values=np.array(stats)
    print(path.name,'best_ms',best,'best',values[values[:,9].argmax()],'last',values[-1])
    np.savez(path.with_name('physical-'+path.name),measures=values)
if __name__=='__main__':
    inspect(next((ROOT/'evidence'/sys.argv[1]).glob('06f*.npz')))
