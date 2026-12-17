"""Offline-only functional traces starting at a previously authenticated continuation.
No event injection or claim that the original prerequisites were met.
"""
import hashlib,sys
from collections import defaultdict
from audit_io import load,mj,ROOT,json,np,output,Path
from pad_fixture import SPEC,NAME
from experiments.bh03_open_exam import HANDS,SITES,fits,pin_fits

def inspect(folder,first,root=None,out_dir=None):
    root=Path(root) if root else ROOT/'evidence'
    path=root/folder
    file=next(path.glob('06f*.npz'));src=np.load(file)
    s=json.loads(str(src['summary']))
    prev=[(t,v) for t,k,v in s['actions'] if k=='verified_continuation']
    i=next(i for i,(_,v) in enumerate(prev) if v['path'].startswith(first+'/'))
    packet=np.load(path/'pad_install.npz')
    m=load(root);d=mj.MjData(m)
    m.eq_data[:]=packet['eq_after']
    active=m.eq_active0.copy();active[m.equality(NAME).id]=True
    parts=[]
    for j,(t,v) in enumerate(prev[i:],i):
        parent=root/v['path']
        assert hashlib.sha256(parent.read_bytes()).hexdigest()==v['sha']
        if j==i:
            timed=root/(parent.stem+'.'+str(t+v['ms'])+'.resume.npz')
            cache=np.load(timed if timed.exists() else root/(parent.stem+'.resume.npz'))
            mj.mj_setState(m,d,cache['state'],SPEC)
            assert int(round(d.time*1000))+1==t+v['ms']
        parts.append(np.load(parent)['rows'][v['ms']-1 if j==i else 0:v['ms']])
    parts.append(src['rows'])
    names=[m.body(m.body_weldid[b]).name if m.body(m.body_weldid[b]).name in (*HANDS['left'],*HANDS['right'],'product_f1') else m.body(b).name for b in m.geom_bodyid]
    fingers=HANDS['left']|HANDS['right']
    out=[];buf=np.empty(6)
    for rows in parts:
        for r in rows:
            d.ctrl[:]=r[m.nq:]
            mj.mj_step(m,d)
            assert np.array_equal(d.qpos,r[:m.nq]) and np.array_equal(d.eq_active,active)
            f=defaultdict(float)
            for j,c in enumerate(d.contact):
                a,b=[names[g] for g in c.geom]
                if a not in fingers and b not in fingers and 'test30' not in (a,b) and 'sense_pad' not in (a,b):continue
                mj.mj_contactForce(m,d,j,buf)
                f[a,b]+=buf[0];f[b,a]+=buf[0]
            pad=max(sum(f[k,'sense_pad'] for k in hand) for hand in HANDS.values())
            q=d.joint('product_f2_flex').qpos[0];u=d.ctrl[m.actuator('product_f2_flex').id]
            free=all(sum(f[k,n] for k in hand for n in (*SITES,'BH_palm','gear_motor','product_rotor','printed_link','sense_pad','product_f1','product_thumb'))<=.25 for hand in HANDS.values())
            stable=all(fits(d,p,n,off,2,3) for n,(p,off) in SITES.items())
            block='test30';z=d.body(block).xpos[2]
            hold=['product_thumb','sense_pad','product_f1']
            only=all(not x or k in (*hold,'printed_link') for (a,k),x in f.items() if a==block)
            opposed=all(f[block,k]>.1 for k in hold)
            released=stable and z<.81 and f[block,'world']>.05 and all(d.joint('product_'+n+'_flex').qpos[0]<-.05 for n in ['f1','f2','thumb']) and sum(f[block,k] for k in (*hold,'printed_link'))<.01
            out.append([round(d.time*1000),pad,q,u,pin_fits(d),stable,free,stable and free,z,*(f[block,k] for k in hold),opposed,only,stable and opposed and only and z>.823,released])
    a=np.array(out)
    assert a[-1,0]==s['end']
    np.savez(output(out_dir,path,'functional_trace.npz'),rows=a,source=hashlib.sha256(file.read_bytes()).hexdigest(),columns='ms pad_N flex cmd pin stable free rest block_z_m thumb_N pad_N F1_N opposed isolated load release')
    print(ordered(a))

def ordered(a):
    # A block resting on the table before pickup is not a release.
    if not np.all(np.diff(a[:,0])==1):raise ValueError('non-contiguous ms')
    def spans(col,start):
        edges=np.flatnonzero(np.diff(np.r_[False,a[start:,col]>0,False]))
        return (edges+start).reshape(-1,2)
    offset=0
    result={}
    for key,col,dwell in [('rest',7,2000),('load',14,2000),('release',15,1)]:
        runs=[(i,j) for i,j in spans(col,offset) if j-i>=dwell]
        if not runs:break
        offset=runs[0][0]+dwell
        i,j=max(runs,key=lambda r:r[1]-r[0])
        result[key]=dict(first_ms=int(a[runs[0][0],0]),longest_ms=int(j-i),
                         start_ms=int(a[i,0]),end_ms=int(a[j-1,0]),total_ms=int(sum(v-u for u,v in runs)))
        if key=='load':result[key]['min_height_m_thumb_pad_f1_N']=a[i:j,8:12].min(axis=0).tolist()
    return result
if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('folder')
    p.add_argument('--root')
    p.add_argument('--out',dest='out_dir')
    p.add_argument('first')
    inspect(**vars(p.parse_args()))
