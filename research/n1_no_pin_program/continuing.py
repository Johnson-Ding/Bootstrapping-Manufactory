import numpy as np,hashlib,json
from nail_model import mj
from post import Post
from goal_harness import rotation

def continue_grasp(folder,io,b,rec,session,mounted=False,loaded=False,seated=False,backed=False,driven=False,second=False,approach=False,cache_dir=None):
    label='u09' if approach else 'u04' if second else 't05' if driven else 'd05' if backed else 's09' if seated else 's01' if loaded else 'm09' if mounted else 'p06'
    src=next((folder/label).glob('06f*.npz'))
    sha=hashlib.sha256(src.read_bytes()).hexdigest()
    if approach:
        assert sha=='aa4b3e8dc7c4d7cebc8efa0eab4dfc4978d9b15083f13d6d56ccbcb31f4f25df'
        second=True
    elif second:assert sha=='018a68a1d682cec7b1c2bb9f9a7e98d4523ec358dd81c71858aca31a4207598a'
    elif driven:assert sha=='729db15d4efc65b1f176fe85387ed88f45c4638e8ad320335c6ff175dfa28c6a'
    elif backed:assert sha=='b6c96154dc12083d64fabe6182522ce0172ffee693ef8fe8c29129c535786dba'
    elif seated:assert sha=="04575e4d07c8bb84ec8ab6a78ed6735aeebec01ae340d56efbfc3af1291062db"
    elif loaded:assert sha=='e6bf6478b1b3b9dd3fb91c21e39e8e16a1c05dfc9fac947bb6c92fa0029a45c8'
    elif mounted:assert sha=='68b986e3f925af9077f0d74028a428e0b4db11196f4f9439d426cce6a608783c'
    else:assert sha=='8e494a23d15bc7637c880d08ae83070b0100877e9f47e151bdf36015d6aff280'
    data=np.load(src)
    rows=data['rows']
    meta=json.loads(str(data['summary']))
    if second:
        # End at the last achieved move, before the rejected IK preview at this same millisecond.
        j=next(i for i,(t,k,g) in enumerate(meta['actions']) if t==meta['end'] and k=='return')
        meta['actions']=meta['actions'][:j+1]
    dec=[(t,g) for t,k,g in meta['actions'] if k=='decision']
    t,g=dec[-1]
    assert g['phase']==('fit_fast_turn' if approach else 'fit_fast_out' if second else 'fit_tool_pair_off' if driven else 'fit_tool_stop' if backed else 'fit_fast_check' if seated else 'fit_fast_lift' if loaded else 'fit_mount_inspect' if mounted else 'fit_pad_lift') and io.steps==meta['action_start']
    m=io.m
    cache=(cache_dir or folder/label)/('resume-'+sha+'.npz')
    spec=mj.mjtState.mjSTATE_INTEGRATION
    parent='u04' if approach else 't05'
    if cache.exists():
        c=np.load(cache)
        mj.mj_setState(m,io.d,c['state'],spec)
        io.net.buf.clear()
        io.net.buf.extend(c['buf'])
        io.steps=meta['end']-1
    elif not cache_dir and second and any((folder/parent).glob('resume-*.npz')):
        c=np.load(next((folder/parent).glob('resume-*.npz')))
        mj.mj_setState(m,io.d,c['state'],spec)
        io.net.buf.clear()
        io.net.buf.extend(c['buf'])
        io.steps=round(io.d.time*1000)
        assert meta['action_start']<=io.steps<t
    for row in rows[io.steps-meta['action_start']:]:
        if io.steps==meta['end']-1 and not cache.exists():
            state=np.empty(mj.mj_stateSize(m,spec))
            mj.mj_getState(m,io.d,state,spec)
            np.savez(cache,state=state,buf=np.array(io.net.buf))
        if io.steps>=t and (io.steps-t)%10==0:
            io.net.buf.append(np.r_[io.d.qpos[:33],io.channels()].astype('f'))
        io.d.ctrl[:]=row[m.nq:]
        mj.mj_step(m,io.d)
        io.steps+=1
        assert np.array_equal(io.d.qpos,row[:m.nq])
    assert io.steps==meta['end']
    session.seq=g['seq']
    session.last=next(v['reason'] for j,k,v in meta['actions'] if k=='return' and j==io.steps)
    rec.rows.extend(rows)
    rec.events.extend([e for e in meta['actions'] if e[0]>=meta['action_start'] and e[1] not in ('end','prefix') and (e[0]<io.steps or e[1]=='return')])
    rec.events.append((io.steps,'grasp_source',sha))
    b.stage='thumb' if mounted else 'pad'
    b.phase=g['phase']
    b.fit.post=p=Post(b.fit.mount,b.fit.faces)
    p.R=rotation(g['goal']['rot'])
    p.center=np.array(next(a['feedback']['face'] for _,k,a in meta['actions'] if k=='policy'))
    b.evidence['link']=dict(ms=meta['action_start'],observation=dict(seat=p.mount))

    if second:
        from palm import Palm
        from whole import BodyIK
        from fastener import Fastener
        b.stage='seat5'
        base=next(v['points']['palm_face'] for j,k,v in meta['actions'] if k=='sensor' and j==142844)
        p.palm=Palm(np.array(base))
        p.palm.fast=f=Fastener(p.palm.base)
        f.second=True
        f.close=g['goal']['grip']
        f.R=g['goal']['rot']
        f.angle=g['goal']['aux']['opposition'][0]
        io.body=BodyIK(io.m,False,'left')
        io.body.stationary=approach
        io.body.left_goal=np.array(next(v for j,k,v in meta['actions'] if k=='sensor' and j==204061)['hands']['right']['xyz'])*.001+[-.095,-.04,.005]
        return
    if driven:backed=True
    if backed:
        seated=True
    if mounted or loaded or seated:
        from palm import Palm
        from whole import BodyIK
        last=next(v for t,k,v in meta['actions'] if t==io.steps and k=='sensor')
        ref=next(v for jt,k,v in meta['actions'] if k=='sensor' and jt==(142844 if seated else io.steps))
        p.palm=Palm(np.array(ref['points']['palm_face']))
        if loaded or seated:
            from fastener import Fastener
            b.stage='seat4'
            p.palm.fast=f=Fastener(p.palm.base)
            if backed:
                from driver import Driver
                f.driver=drv=Driver(f.base)
                b.stage='tight4'
                obs=next(v for jt,k,v in meta['actions'] if k=='sensor' and jt==154815)
                drv.head=np.mean([v for k,v in obs['points'].items() if k.startswith('screw') and np.linalg.norm(np.array(v)-f.base-[-19.5,-50.,10.5])<5],axis=0)
                drv.rot=np.array(g['goal']['rot'])
                return
            f.close=g['goal']['grip']
            f.R=g['goal']['rot']
            f.angle=g['goal']['aux']['opposition'][0]
            io.body=BodyIK(io.m,False,'left')
            io.body.left_goal=np.array(next(v for j,k,v in meta['actions'] if k=='sensor' and j==129276)['hands']['right']['xyz'])*.001+[-.19,-.195,.105]
            return
        io.body=BodyIK(io.m,False,'right')
        io.body.stationary=True
        io.body.left_goal=np.array(next(v for j,k,v in meta['actions'] if k=='sensor' and j==114686)['hands']['left']['xyz'])*.001
