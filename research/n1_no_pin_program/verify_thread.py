"""Offline local fastener receipts after s09. All antecedents for the thumb are physical contacts."""
from score_no_pin import *
def check(label):
    m=load()
    d=mj.MjData(m)
    src=next((ROOT/'evidence/s09').glob('06f*.npz'))
    sha=digest(src)
    assert sha=='04575e4d07c8bb84ec8ab6a78ed6735aeebec01ae340d56efbfc3af1291062db'
    path=next((ROOT/'evidence'/label).glob('06f*.npz'))
    data=np.load(path)
    rows=data['rows']
    base=np.load(src)['rows']
    assert np.array_equal(rows[:len(base)],base)
    cache=np.load(src.parent/('resume-'+sha+'.npz'))
    mj.mj_setState(m,d,cache['state'],mj.mjtState.mjSTATE_INTEGRATION)
    marks=[]
    ex=Measurements(m,marks.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):ex.names[j]=name
    peak=0
    low=1000
    series=[]
    for j,row in enumerate(rows[len(base)-1:]):
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq])
        assert np.array_equal(d.eq_active,m.eq_active0)
        ex.update(d)
        t=round(d.time*1000)
        if t>=169600:
            head=d.body('screw_5')
            tip=d.geom('flat_bit').xpos-d.body('spindle').xmat.reshape(3,3)[:,2]*.001
            line=(tip-head.xpos)*1000
            gap=np.linalg.norm(line[:2])
            low=min(gap,low)
            peak=max(peak,float(d.joint('turn_5').qpos[0]))
            if t%10==0:series.append([t,*line,d.joint('turn_5').qpos[0],d.joint('feed_5').qpos[0]*1000,ex.credit[5],ex.seconds[5]])
    result=dict(ms=t,sha=digest(path),source=sha,events=marks,peak_turn=peak,turn=float(d.joint('turn_5').qpos[0]),feed_mm=float(d.joint('feed_5').qpos[0]*1000),credit=float(ex.credit[5]),paired_s=float(ex.seconds[5]),closest_xy_mm=low)
    print(js(result))
    (path.parent/'thread.json').write_text(js(result))
    np.save(path.parent/'thread.npy',series)
if __name__=='__main__':check(sys.argv[1])
