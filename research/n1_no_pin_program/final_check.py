"""Read-only local contact windows. No examiner state or marks are populated."""
from chain import ARCH,source,digest
from score_no_pin import load as load_model,mj,FINGERS,pose,fits,SITES
from experiments.bh03_open_exam import HANDS
import pad_service as service
import sys,numpy as np,json
from collections import defaultdict

def check(label):
    f=source(label)
    data=np.load(f)
    a=json.loads(str(data['summary']))
    p=source(a['source'])
    assert digest(p)==a['parent']
    prev=np.load(p)
    m=load_model();d=mj.MjData(m)
    service.configure(m)
    mj.mj_setState(m,d,prev['state'],mj.mjtState.mjSTATE_INTEGRATION)
    row=prev['rows'][-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(row[:m.nq],d.qpos)
    target=service.active(m)
    names=[m.body(m.body_weldid[j]).name for j in m.geom_bodyid]
    parts=set(SITES)|{'BH_palm','gear_motor','product_rotor','printed_link','sense_pad','product_f1','product_thumb'}
    hands=set.union(*HANDS.values())
    codes=np.array([1 if n=='test30' else 2 if n in hands else 4 if n in parts else 0 for n in names])
    buf=np.empty(6)
    series=[]
    best=defaultdict(int);start={};runs=defaultdict(int)
    for row in data['rows']:
        d.ctrl[:]=row[m.nq:];t=round(d.time*1000)
        ok=all(fits(d,p,f,off,2,3) for f,(p,off) in SITES.items())
        support=defaultdict(float);load=defaultdict(float)
        g=d.contact.geom;code=codes[g[:,0]]|codes[g[:,1]]
        for i in np.flatnonzero((code&1)|(code==6)):
            x,y=[names[j] for j in g[i]]
            mj.mj_contactForce(m,d,i,buf)
            if 'test30' in (x,y):load[x if y=='test30' else y]+=buf[0]
            else:support[(x if x in hands else y).split('_')[0]]+=buf[0]
        z=d.body('test30').xpos[2]*1000
        opp=[load[n] for n in ['product_f1','sense_pad','product_thumb']]
        env=sum(v for n,v in load.items() if n not in ('product_f1','sense_pad','product_thumb','printed_link'))
        release=ok and z<810 and load['world']>.05 and all(d.joint('product_'+n+'_flex').qpos[0]<-.05 for n in ('f1','f2','thumb')) and sum(opp)+load['printed_link']<.01
        for k,test in dict(rest=ok and max(support.values(),default=0.)<=.25,load=ok and min(opp)>.1 and env==0 and z>823,release=release).items():
            runs[k]=runs[k]+1 if test else 0
            if runs[k]>best[k]:
                best[k]=runs[k];start[k]=t-best[k]+1
        series.append([t,z,*opp,env,support['left'],support['right'],int(ok),int(release)])
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq]) and np.array_equal(d.eq_active,target)
    result=dict(local_only=True,segment=digest(f),ms=[a['start'],a['end']],start=start,continuous_ms=best,fields='ms height_mm f1_N pad_N thumb_N other_N left_N right_N stable release'.split())
    print(result)
    (ARCH/label/'windows.json').write_text(json.dumps(result,indent=2))
    np.save(ARCH/label/'windows.npy',np.array(series))
if __name__=='__main__':
    for label in sys.argv[1:]:check(label)
