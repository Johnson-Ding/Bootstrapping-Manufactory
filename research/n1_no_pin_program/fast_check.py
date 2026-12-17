"""Offline audit for the second screw after the sealed approach, independent of the actor."""
from chain import history,ARCH,digest
from score_no_pin import Measurements,load,mj,FINGERS,js,pose,np,sys
def audit(label,start='b04',j=4):
    files=history(label)
    cut=next(i for i,f in enumerate(files) if f.parent.name==start)
    cache=np.load(files[cut])
    m=load()
    import pad_service as service,json
    prog=json.loads(str(cache['summary']))['end']>service.AT
    if prog:service.configure(m)
    expected=service.active(m) if prog else m.eq_active0
    d=mj.MjData(m)
    mj.mj_setState(m,d,cache['state'],mj.mjtState.mjSTATE_INTEGRATION)
    row=cache['rows'][-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(d.qpos,row[:m.nq])
    marks=[]
    ex=Measurements(m,marks.append)
    for idx,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):ex.names[idx]=name
    if prog:
        # Local diagnostic only. Carry over the fresh module observations
        # from an authenticated ancestor, without creating any new events.
        prior={f.parent.name:f for f in files[:cut+1]}
        test=json.loads((ARCH/'q08/program.json').read_text())
        assert digest(prior['q08'])==test['evidence'] and test['intervention']==service.AT
        times=test['measured_ms']
        assert service.AT<times['touch']<times['bend']<times['return']<d.time*1000
        ex.done.update(['touch_test','bent','module_test'])
    series=[]
    for path in files[cut+1:]:
        print(path.parent.name,marks,flush=True)
        for row in np.load(path)['rows']:
            d.ctrl[:]=row[m.nq:]
            ex.update(d)
            t=round(d.time*1000)
            if t%10==0:
                x,Q=pose(d,f'screw_{j}','spindle')
                tip=x*1000-Q[:,2]*136
                series.append([t,*tip,Q[2,2],d.joint(f'turn_{j}').qpos[0],d.joint(f'feed_{j}').qpos[0]*1000,ex.credit[j],ex.seconds[j]])
            mj.mj_step(m,d)
            assert np.array_equal(row[:m.nq],d.qpos)
            assert np.array_equal(d.eq_active,expected)
    result=dict(local_only=True,prior_module=test if prog else None,ms=round(d.time*1000),events=marks,sha=digest(path),peak_credit=max(v[-2] for v in series),credit=ex.credit[j],paired_s=ex.seconds[j],feed_mm=d.joint(f'feed_{j}').qpos[0]*1000,turn=d.joint(f'turn_{j}').qpos[0])
    (ARCH/label/'fast.json').write_text(js(result))
    np.save(ARCH/label/'fast.npy',series)
    print(js(result))
if __name__=='__main__':audit(sys.argv[1],sys.argv[2],int(sys.argv[3])) if len(sys.argv)==4 else audit(sys.argv[1])
