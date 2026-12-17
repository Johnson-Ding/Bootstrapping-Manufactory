"""Isolated plant-side service at the verified x04 boundary. No policy input."""
from pathlib import Path
import hashlib,json
import numpy as np
from nail_model import mj
from goal_harness import rotation

AT=584273
PARENT='979c60af80b70b5712d9a5e4f04656423f2e6caf12af53892a910afa057ab117'
REL=np.array([0.,-.0173314,.0994494])
ANGLE=np.radians(108.)
QUAT=np.array([np.cos(ANGLE/2),np.sin(ANGLE/2),0.,0.])
ROOT=Path(__file__).resolve().parent/'evidence/recovery_install'
def configure(m):
    e=m.equality('fasten_pad')
    assert not m.eq_active0[e.id]
    assert [m.body(int(j)).name for j in [e.obj1id[0],e.obj2id[0]]]==['printed_link','sense_pad']
    assert np.array_equal(e.data[:3],np.zeros(3))
    e.data[3:10]=np.r_[REL,QUAT]
    return e.id

def active(m):
    v=m.eq_active0.copy()
    v[m.equality('fasten_pad').id]=True
    return v

def state(m,d):
    spec=mj.mjtState.mjSTATE_INTEGRATION
    a=np.empty(mj.mj_stateSize(m,spec))
    mj.mj_getState(m,d,a,spec)
    return a

def attach(m,d,save=False):
    return install(m,d,ROOT,AT,PARENT,save)

def install(m,d,folder,ms,parent_hash,save=False):
    assert round(d.time*1000)==ms and np.array_equal(d.eq_active,m.eq_active0)
    before=state(m,d)
    params=m.eq_data.copy()
    pad=m.body('sense_pad')
    j=int(pad.jntadr[0]);q=m.jnt_qposadr[j];v=m.jnt_dofadr[j]
    assert m.jnt_type[j]==mj.mjtJoint.mjJNT_FREE
    orig=d.qpos[q:q+7].copy()
    oldv=d.qvel[v:v+6].copy()
    # Read the parent only inside the installation operation. World linear velocity
    # at the pad centre and angular velocity in the pad frame match the parent.
    s=mj.MjData(m)
    s.qpos[:]=d.qpos
    s.qvel[:]=d.qvel
    mj.mj_kinematics(m,s)
    mj.mj_comPos(m,s)
    parent=s.body('printed_link')
    R=parent.xmat.reshape(3,3)
    point=parent.xpos+R@REL
    basis=R@rotation([ANGLE,0,0])
    J=np.empty((6,m.nv))
    mj.mj_jac(m,s,J[:3],J[3:],point,parent.id)
    vel=J@s.qvel
    d.qpos[q:q+3]=point
    mj.mju_mat2Quat(d.qpos[q+3:q+7],basis.ravel())
    d.qvel[v:v+6]=np.r_[vel[:3],basis.T@vel[3:]]
    d.qacc_warmstart[v:v+6]=0.
    i=configure(m)
    d.eq_active[i]=True
    assert np.array_equal(d.eq_active,active(m))
    assert np.array_equal(s.qpos[:q],d.qpos[:q]) and np.array_equal(s.qpos[q+7:],d.qpos[q+7:])
    assert np.array_equal(s.qvel[:v],d.qvel[:v]) and np.array_equal(s.qvel[v+6:],d.qvel[v+6:])
    assert np.array_equal(np.delete(m.eq_data,i,axis=0),np.delete(params,i,axis=0))
    after=state(m,d)
    record=dict(kind='program_install',parent=parent_hash,ms=ms,body='sense_pad',relative_to='printed_link',
        constraint='fasten_pad',index=i,relative_mm=1000*REL,rot_x_deg=108,initial=orig,installed=d.qpos[q:q+7].copy(),
        velocity_before=oldv,velocity_after=d.qvel[v:v+6].copy(),before_sha=hashlib.sha256(before).hexdigest(),after_sha=hashlib.sha256(after).hexdigest())
    summary=json.dumps(record,default=lambda x:x.tolist(),indent=2)
    if save and not folder.exists():
        folder.mkdir()
        np.savez_compressed(folder/'states.npz',before=before,after=after,old=params[i],new=m.eq_data[i])
        (folder/'event.json').write_text(summary)
    assert (folder/'event.json').read_text()==summary
    snap=np.load(folder/'states.npz')
    assert np.array_equal(snap['before'],before) and np.array_equal(snap['after'],after)
    return json.loads(summary)
