"""Program installation at a recorded boundary, outside the policy and examiner."""
import numpy as np
import mujoco as mj

SPEC=mj.mjtState.mjSTATE_INTEGRATION
NAME='fasten_pad'
def state(m,d):
    buf=np.empty(mj.mj_stateSize(m,SPEC))
    mj.mj_getState(m,d,buf,SPEC)
    return buf

def apply(m,d):
    root=m.body('printed_link')
    pad=m.body('sense_pad')
    eq=m.equality(NAME).id
    assert (m.eq_obj1id[eq],m.eq_obj2id[eq])==(root.id,pad.id)
    assert not d.eq_active[eq]
    before=d.eq_active.copy()
    old=m.eq_data.copy()
    # Design relative transform from BH03. Never expose these poses to the policy.
    angle=np.deg2rad(108.)
    local=np.r_[0.,-.0173314,.0994494,np.cos(angle/2),np.sin(angle/2),0.,0.]
    a=int(m.jnt_qposadr[root.jntadr[0]])
    b=int(m.jnt_qposadr[pad.jntadr[0]])
    i=int(m.jnt_dofadr[root.jntadr[0]])
    j=int(m.jnt_dofadr[pad.jntadr[0]])
    oldq=d.qpos.copy()
    oldv=d.qvel.copy()
    R=np.empty(9);B=np.empty(9)
    mj.mju_quat2Mat(R,d.qpos[a+3:a+7])
    mj.mju_quat2Mat(B,local[3:])
    R=R.reshape(3,3);B=B.reshape(3,3)
    d.qpos[b:b+3]=d.qpos[a:a+3]+R@local[:3]
    mj.mju_mulQuat(d.qpos[b+3:b+7],d.qpos[a+3:a+7],local[3:])
    d.qvel[j:j+3]=d.qvel[i:i+3]+R@np.cross(d.qvel[i+3:i+6],local[:3])
    d.qvel[j+3:j+6]=B.T@d.qvel[i+3:i+6]
    m.eq_data[eq,3:10]=local
    d.eq_active[eq]=True
    before[eq]=True
    old[eq,3:10]=local
    oldq[b:b+7]=d.qpos[b:b+7]
    oldv[j:j+6]=d.qvel[j:j+6]
    assert np.array_equal(old,m.eq_data) and np.array_equal(before,d.eq_active)
    assert np.array_equal(oldq,d.qpos) and np.array_equal(oldv,d.qvel)
    return dict(ms=int(round(d.time*1000)),joint=NAME,parent='printed_link',child='sense_pad',
                relpose=local.tolist(),program_install=True,manual_score=False)

def record(m,d,path):
    pre=state(m,d);eq=m.eq_data.copy()
    event=apply(m,d)
    np.savez(path,ms=event['ms'],before=pre,after=state(m,d),eq_before=eq,eq_after=m.eq_data)
    return event

def replay(m,d,archive):
    assert round(d.time*1000)==int(archive['ms'])
    assert np.array_equal(state(m,d),archive['before'])
    assert np.array_equal(m.eq_data,archive['eq_before'])
    event=apply(m,d)
    assert np.array_equal(state(m,d),archive['after'])
    assert np.array_equal(m.eq_data,archive['eq_after'])
    return event
