"""Offline checks of second spindle motion after the verified reverse event."""
from bolt_audit33 import ContactTrace,FINGERS,ROOT,np,mj,load,pose,json,hashlib,sys

def inspect(folder):
    path=next((ROOT/'evidence'/folder).glob('06f*.npz'))
    src=next((ROOT/'evidence/t152-tilt').glob('06f*.npz'))
    assert hashlib.sha256(src.read_bytes()).hexdigest()=='a98848100df486973098ab6a13076664995a583b6532e81efe284b0454a287c2'
    a=np.load(src)
    cut=next(t for t,k,v in json.loads(str(a['summary']))['actions'] if k=='decision' and v['phase']=='fit_tool_pair_next_forward')
    base=a['rows'];start=json.loads(str(a['summary']))['end']-len(base)
    saved=np.load(path)
    rows=base[cut-start:] if path==src else saved['rows']
    assert json.loads(str(saved['summary']))['end']==cut+len(rows)
    m=load();d=mj.MjData(m)
    state=np.load(ROOT/'evidence'/(src.stem+'.resume.npz'))['state']
    mj.mj_setState(m,d,state,mj.mjtState.mjSTATE_INTEGRATION)
    d.ctrl[:]=base[cut-start-1,m.nq:]
    mj.mj_step(m,d)
    assert round(d.time*1000)==cut and np.array_equal(d.qpos,base[cut-start-1,:m.nq])
    events=[]
    j=ContactTrace(m,events.append)
    for g,b in enumerate(m.geom_bodyid):
        n=m.body(m.body_weldid[b]).name
        if n in (*FINGERS,'product_f1'):j.names[g]=n
    buf=np.empty(6)
    samples=[]
    for i,row in enumerate(rows):
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq]) and np.array_equal(d.eq_active,m.eq_active0)
        j.update(d)
        support=0.
        for ix,c in enumerate(d.contact):
            names={j.names[g] for g in c.geom}
            if names.intersection(('left_thumb','left_f1','left_f2')) and names.intersection(('BH_thumb','product_rotor','BH_palm')):
                mj.mj_contactForce(m,d,ix,buf)
                support+=buf[0]
        x,Q=pose(d,'screw_4','spindle')
        u=x*1e3-Q[:,2]*136
        samples.append([cut+i+1,support,*u,Q[2,2],j.prev[4],j.seconds[4],j.credit[4]])
        if i%1000==999:
            v=np.array(samples[-1000:])
            print(cut+i+1,np.round(np.r_[(v[:,1]>.25).mean(),np.median(v[:,1:5],0),v[-1,-3:]],3))
            if d.ctrl[m.actuator('power').id]==0 and j.prev[4]>22:break
    print(events)
    np.savez(path.with_name('contact-'+path.name),events=json.dumps(events),samples=np.array(samples))
if __name__=='__main__':inspect(sys.argv[1])
