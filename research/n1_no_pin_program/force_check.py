"""Analyse contact failures after sealing. No controller imports this module."""
from score_no_pin import *
from collections import defaultdict

def inspect(label):
    src=next((ROOT/'evidence/d05').glob('06f*.npz'))
    sha=digest(src)
    assert sha=='b6c96154dc12083d64fabe6182522ce0172ffee693ef8fe8c29129c535786dba'
    path=next((ROOT/'evidence'/label).glob('06f*.npz'))
    rows=np.load(path)['rows']
    base=np.load(src)['rows']
    assert np.array_equal(rows[:len(base)],base)
    m=load()
    d=mj.MjData(m)
    mj.mj_setState(m,d,np.load(src.parent/('resume-'+sha+'.npz'))['state'],mj.mjtState.mjSTATE_INTEGRATION)
    names=[m.body(i).name for i in m.geom_bodyid]
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):names[j]=name
    buf=np.zeros(6)
    bit=m.geom('flat_bit').id
    vals=[]
    t0=None
    active=0
    total=0
    credit=0
    prev=0
    for row in rows[len(base)-1:]:
        d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq])
        turn=d.joint('turn_5').qpos[0]
        delta=turn-prev
        prev=turn
        ms=round(d.time*1000)
        if ms<176000:continue
        f=defaultdict(float)
        axial=0.
        for i,c in enumerate(d.contact):
            g,h=c.geom
            a,b=names[g],names[h]
            if not (a.startswith(('left_','right_','spindle','BH_thumb','product_rotor')) or b.startswith(('left_','right_','spindle','BH_thumb','product_rotor'))):continue
            mj.mj_contactForce(m,d,i,buf)
            f[a,b]+=buf[0]
            f[b,a]+=buf[0]
            if bit in (g,h) and 'screw_5' in (a,b):
                axial+=max(0,(1 if a=='spindle' else -1)*buf[0]*np.dot(c.frame[:3],-d.body('screw_5').xmat.reshape(3,3)[:,2]))
        support=sum(f['left_'+u,v] for u in ('thumb','f1','f2') for v in ['BH_palm','product_rotor','BH_thumb','BH_thumb'])
        x,R=pose(d,'screw_5','spindle')
        tip=x*1000-R[:,2]*136
        engaged=np.linalg.norm(tip[:2])<1 and .8<tip[2]<2.2 and R[2,2]>.996
        spin=d.joint('spin').qvel[0]>0 and d.ctrl[m.actuator('power').id]>0
        seat=fits(d,'product_rotor','BH_thumb',[0,-36,0],1.2,2.5) and f['product_rotor','BH_thumb']>.005
        grip=min(f['right_thumb','power_driver'],sum(f['right_'+a,'power_driver'] for a in ('f1','f2')))
        ok=grip>.1 and support>.25 and axial>=.15 and engaged and seat and spin
        if ok and delta>0:
            active+=1
            credit+=min(delta,.015)
        if delta<0:credit=max(0,credit+delta)
        vals.append([support,axial,grip,engaged,seat,spin,ok,delta>0])
        if ms%500==0:
            v=np.array(vals)
            print(ms,'med N',np.median(v[:,:3],axis=0).round(2),'pass% ',(100*(v>[.25,.15,.1,0,0,0,0,0]).mean(0)).round().astype(int),'turn',round(turn,2),'credit',round(credit,3),'ms',active,flush=True)
            vals=[]
if __name__=='__main__':inspect(sys.argv[1])
