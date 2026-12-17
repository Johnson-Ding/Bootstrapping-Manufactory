import numpy as np,json,hashlib
from pathlib import Path
from nail_model import load,mj
from goal_harness import logrot
def report():
    m=load()
    d=mj.MjData(m)
    src=next(Path('../evidence/t61-tilt').glob('*.npz'))
    sha=hashlib.sha256(src.read_bytes()).hexdigest()
    assert sha=='78397298805d4355a2ae2cef34cec85dd1f196eab6ce47af189aedb0d9452336'
    a=np.load(src)
    meta=json.loads(str(a['summary']))
    rows=a['rows']
    begin=meta['end']-len(rows)
    for t,k,g in meta['actions']:
        if k!='decision':continue
        if g['phase']=='fit_link_pinabove':cut=t;break
        print(t,g['phase'])
    print(begin,cut)
    records=[]
    for t in range(begin+1,cut+1):
        d.qpos[:]=rows[t-begin-1,:m.nq]
        mj.mj_kinematics(m,d)
        a,b=d.body('product_f2'),d.body('printed_link')
        x=np.linalg.norm(b.xpos-a.xpos)*1000
        r=np.degrees(np.linalg.norm(logrot(a.xmat.reshape(3,3).T@b.xmat.reshape(3,3))))
        records.append((t,x,r))
    ok=[z for z in records if z[1]<=.8 and z[2]<=2]
    print(ok[:1],ok[-1:],records[-1])
    print([r for r in records[-2600:] if r[0]%250==0])
    Path('../evidence/seat.json').write_text(json.dumps(dict(cut=cut,sha=sha,first=ok[:1],last=ok[-1:],cut_mm_deg=records[-1],passed=bool(ok))))
    for t,k,g in meta['actions']:
        if k=='sensor' and t==cut:print(g['hands'])
if __name__=='__main__':report()
