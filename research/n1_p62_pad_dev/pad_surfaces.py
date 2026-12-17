"""Independent geometry-resolved contact replay for a verified interval."""
import argparse
from audit_io import digest,load,np,mj,Path,json,output
from pad_fixture import SPEC,NAME
from experiments.bh03_open_exam import HANDS

def measure(root,first,last,out):
    meta=json.loads((root/'index.json').read_text())
    m=load(root)
    d=mj.MjData(m)
    packet=root/'p62-tilt/pad_install.npz'
    assert digest(packet)==meta['pad_sha256']
    m.eq_data[:]=np.load(packet)['eq_after']
    active=m.eq_active0.copy()
    active[m.equality(NAME).id]=True
    ids={m.geom(k).id:k for k in ('sense_face','sense_tip')}
    robot=HANDS['left']|HANDS['right']
    buf=np.empty(6)
    rows=[];keys={};sources={};detail=[]
    segments=meta['segments']
    idx=next(i for i,x in enumerate(segments) if x['t']<=first<x['t']+x['rows'])
    for i in range(idx-1,len(segments)):
        s=segments[i];path=root/s['source']
        assert digest(path)==s['sha256']
        sources[s['source']]=s['sha256']
        start=0
        if i==idx-1:
            start=s['rows']-1
            cache=root/(path.stem+'.'+str(s['t']+s['rows'])+'.resume.npz')
            if not cache.exists():cache=root/(path.stem+'.resume.npz')
            sources[cache.name]=digest(cache)
            mj.mj_setState(m,d,np.load(cache)['state'],SPEC)
        assert round(d.time*1000)==s['t']+start
        for r in np.load(path)['rows'][start:s['rows']]:
            d.ctrl[:]=r[m.nq:]
            mj.mj_step(m,d)
            assert np.array_equal(d.qpos,r[:m.nq]) and np.array_equal(d.eq_active,active)
            t=round(d.time*1000)
            if t<first:continue
            forces={}
            for j,c in enumerate(d.contact):
                a,b=c.geom
                if a not in ids:a,b=b,a
                if a not in ids:continue
                body=m.geom_bodyid[b]
                hand=m.body(m.body_weldid[body]).name
                name=hand if hand in robot else m.body(body).name
                key=ids[a]+'/'+name+'/'+(m.geom(b).name or str(b))
                keys.setdefault(key,len(keys))
                mj.mj_contactForce(m,d,j,buf)
                forces[key]=forces.get(key,0.)+buf[0]
                if buf[0]>0:
                    R=d.geom_xmat[a].reshape(3,3)
                    xyz=R.T@(c.pos-d.geom_xpos[a])
                    normal=R.T@c.frame[:3]*(1 if c.geom[0]==a else -1)
                    detail.append([t,keys[key],buf[0],*(xyz*1e3),*normal])
            rows.append(forces)
            if t==last:break
        if t==last:break
    assert len(rows)==last-first+1
    data=np.zeros((len(rows),len(keys)))
    for i,row in enumerate(rows):
        for k,v in row.items():data[i,keys[k]]=v
    np.savez(output(out,root,f'surfaces-{first}-{last}.npz'),ms=np.arange(first,last+1),force_N=data,keys=list(keys),sources=json.dumps(sources),contacts=np.array(detail),columns="ms key_index normal_N local_x_mm local_y_mm local_z_mm nx ny nz")
    for key,j in keys.items():
        x=data[:,j]
        k=np.flatnonzero(x>0)
        if len(k):print(key,len(k),k[0]+first,k[-1]+first,x.max(),x.argmax()+first)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('first',type=int)
    p.add_argument('last',type=int)
    p.add_argument('--out',type=Path)
    measure(**vars(p.parse_args()))
