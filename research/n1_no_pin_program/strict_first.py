"""Offline only. Diagnose the unchanged exam from sealed u09 controls."""
from score_no_pin import *
from math import pi

def audit():
    base=ROOT/'evidence/u09'
    src=next(base.glob('06f-*.npz'))
    previous=json.loads((base/'score.json').read_text())
    assert previous['sha']==digest(src)=='aa4b3e8dc7c4d7cebc8efa0eab4dfc4978d9b15083f13d6d56ccbcb31f4f25df'
    data=np.load(src)
    meta=json.loads(str(data['summary']))
    pair=ROOT.parent/'n1_paircheck/runs_v323/pair06/fusion25'
    assert digest(pair/'seal.json')==meta['source']
    proto,_=verify(pair)
    m=load()
    assert stamp(m)==proto['model'] and proto['seed']==5
    chain=[np.memmap(pair/'states.bin','<f8','r',shape=(meta['start'],m.nq+m.nu))]
    for kind,sha in [('verified_prefix','cdf2f46c90754f729ab7f0243f21acf9f70c38bba5ba07f2150d93c975f3b8e7'),('verified_continuation','78397298805d4355a2ae2cef34cec85dd1f196eab6ce47af189aedb0d9452336')]:
        e=next(v for t,k,v in meta['actions'] if k==kind)
        file=ROOT/'evidence'/e['path']
        assert digest(file)==sha
        chain.append(np.load(file)['rows'][:e['ms']])
    chain.append(data['rows'])
    assert sum(map(len,chain))==211841
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('home').id)
    mj.mj_forward(m,d)
    marks=[]
    ex=Exam(m,marks.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):ex.names[j]=name
    first=None
    series=[]
    for i,row in enumerate(itertools.chain.from_iterable(chain),1):
        d.ctrl[:]=row[m.nq:]
        ex.update(d)
        if 169000<=i<=188000 or i==211841:
            x,R=pose(d,'screw_5','spindle')
            tip=x*1000-R[:,2]*136
            series.append([i-1,*tip,R[2,2],d.joint('turn_5').qpos[0],d.joint('feed_5').qpos[0]*1000,ex.credit[5],ex.seconds[5]])
        mj.mj_step(m,d)
        if first is None and not np.array_equal(d.qpos,row[:m.nq]):first=i
        if i%20000==0:print(i,ex.done,flush=True)
    assert first==previous['official_exam_first_divergence_ms']
    assert marks==previous['original_marks']
    v=np.array(series)
    seg=v[(v[:,0]>=177181)&(v[:,0]<184053)]
    xy=np.linalg.norm(seg[:,1:3],axis=1)
    bit=(xy<1)&(seg[:,3]>.8)&(seg[:,3]<2.2)&(seg[:,4]>.996)
    result=dict(source=previous['sha'],events=marks,replicated=True,first_difference_ms=first,peak_turn=float(v[:,5].max()),peak_credit=float(v[:,7].max()),final_turn=float(d.joint('turn_5').qpos[0]),final_feed=float(d.joint('feed_5').qpos[0]*1000),final_credit=ex.credit[5],paired_s=ex.seconds[5],contact_geometry_ms=int(bit.sum()),drive_ms=len(seg),tip_error_median_mm=float(np.median(xy)),standard=dict(turn=7.9*pi,credit=7.5*pi,paired_s=1.5,feed_mm=[1.95,2.06]),measured=previous['physical_bolts']['5'])
    np.save(ROOT/'evidence/strict_first.npy',v)
    (ROOT/'evidence/strict_first.json').write_text(js(result))
    print(js(result))
if __name__=='__main__':audit()
