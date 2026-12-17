"""Local force/fit diagnostic for sealed pad trials. No simulated latches."""
from chain import history,ARCH,digest
from score_no_pin import Measurements,load,mj,FINGERS,js,pose,np,sys,ROOT
import json
from goal_harness import rotation,logrot
def audit(label,start='v28'):
    files=history(label)
    cut=next(i for i,f in enumerate(files) if f.parent.name==start)
    cache=np.load(files[cut])
    m=load()
    d=mj.MjData(m)
    mj.mj_setState(m,d,cache['state'],mj.mjtState.mjSTATE_INTEGRATION)
    row=cache['rows'][-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(d.qpos,row[:m.nq])
    marks=[]
    ex=Measurements(m,marks.append)
    prefix=json.loads((ARCH/'u09/score.json').read_text())
    for event in prefix['no_pin_measured']:
        ex.done.add(event['joint'].removeprefix('fasten_'))
    assert 'link' in ex.done and not {'pad','module_test','pin'}&ex.done
    for idx,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):ex.names[idx]=name
    series=[]
    A=rotation([np.radians(108.),0,0])
    buf=np.zeros(6)
    for path in files[cut+1:]:
        for row in np.load(path)['rows']:
            d.ctrl[:]=row[m.nq:]
            ex.update(d)
            t=round(d.time*1000)
            x,R=pose(d,'printed_link','sense_pad')
            delta=A.T@(1000*x-[0,-17.3314,99.4494])
            force=0.
            for i,c in enumerate(d.contact):
                if {ex.names[g] for g in c.geom}=={'sense_pad','printed_link'}:
                    mj.mj_contactForce(m,d,i,buf)
                    force+=buf[0]
            series.append([t,*delta,*np.degrees(logrot(A.T@R)),force,ex.pad_N,ex.timer['pad']*1000,d.joint('product_f2_flex').qpos[0]])
            mj.mj_step(m,d)
            assert np.array_equal(row[:m.nq],d.qpos)
            assert np.array_equal(d.eq_active,m.eq_active0)
    v=np.array(series)
    summary=dict(start=start,sha=digest(path),through=series[-1][0],events=marks,max_ms=v[:,9].max(),N=v[:,7].max())
    print(js(summary))
    print(v[-1].round(3))
    np.save(ARCH/label/'pad.npy',v)
    (ARCH/label/'pad.json').write_text(js(summary))
if __name__=='__main__':audit(*sys.argv[1:])
