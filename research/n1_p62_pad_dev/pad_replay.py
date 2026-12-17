"""Independent replay of the program installation and sealed continuation.
No automatic attachment or pass event for any manual task.
"""
from audit_io import ROOT,load,mj,np,json,output,Path
from pad_fixture import SPEC,replay,NAME
from experiments.bh03_open_exam import pose
from goal_harness import logrot,rotation
import sys,hashlib

def audit(folder,root=None,out_dir=None):
    root=Path(root) if root else ROOT/'evidence'
    path=root/folder
    packet=np.load(path/'pad_install.npz')
    first=int(packet['ms'])
    f=next(path.glob('06f*.npz'))
    data=np.load(f)
    summary=json.loads(str(data['summary']))
    m=load(root);d=mj.MjData(m)
    mj.mj_setState(m,d,packet['before'],SPEC)
    event=replay(m,d,packet)
    assert sum(v==event for t,k,v in summary['actions'] if k=='program_install' and t==first)==1
    active=m.eq_active0.copy();active[m.equality(NAME).id]=True
    samples=[];parts=[]
    for t,k,v in summary['actions']:
        if k=='verified_continuation' and t>=first:
            parent=root/v['path']
            assert hashlib.sha256(parent.read_bytes()).hexdigest()==v['sha']
            parts.append(np.load(parent)['rows'][:v['ms']])
    parts.append(data['rows'])
    B=rotation([np.deg2rad(108),0.,0.]);buf=np.zeros(6)
    for rows in parts:
        for r in rows:
            d.ctrl[:]=r[m.nq:]
            mj.mj_step(m,d)
            assert np.array_equal(d.qpos,r[:m.nq]) and np.array_equal(d.eq_active,active)
            x,Q=pose(d,'printed_link','sense_pad')
            force=0.
            for j,c in enumerate(d.contact):
                if m.geom('sense_face').id not in c.geom:continue
                if any(m.body(m.body_weldid[m.geom_bodyid[g]]).name in ('left_thumb','left_f1','left_f2','right_thumb','right_f1','right_f2') for g in c.geom):
                    mj.mj_contactForce(m,d,j,buf)
                    force+=buf[0]
            samples.append([round(d.time*1000),np.linalg.norm(x*1000-[0,-17.3314,99.4494]),np.degrees(np.linalg.norm(logrot(B.T@Q))),force,d.joint('product_f2_flex').qpos[0],d.ctrl[m.actuator('product_f2_flex').id]])
    s=np.array(samples)
    assert s[-1,0]==summary['end']
    print('ms',first,summary['end'],'max mm, deg, hand N, rad, command',s[:,1:].max(0),'touch ms',int((s[:,3]>.25).sum()),'end rad',s[-1,4])
    np.savez(output(out_dir,path,'program_pad_replay.npz'),samples=s,source=hashlib.sha256(f.read_bytes()).hexdigest())
if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument('folder')
    p.add_argument('--root')
    p.add_argument('--out',dest='out_dir')
    audit(**vars(p.parse_args()))
