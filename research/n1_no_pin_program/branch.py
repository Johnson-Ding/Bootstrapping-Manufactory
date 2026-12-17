"""Reconstruct a verified continuous prefix at an achieved boundary, without new actions."""
from advance import *
from chain import history
import shutil

def cut(label,end,name):
    assert label.isidentifier() and name.isidentifier()
    folder=ARCH/name
    files=history(label)
    src=files[-1]
    data=np.load(src)
    meta=json.loads(str(data['summary']))
    rec=Log()
    io=Arm(load(),rec,'fusion25',verify('fusion25',5))
    b=Brain(5)
    session=Session(io,rec,b)
    restore(io,session,b,meta['source'])
    assert meta['start']==io.steps<end<meta['end']
    idx=next(i for i,(t,k,g) in enumerate(meta['actions']) if t==end and k=='return' and g['reason']=='achieved')
    actions=meta['actions'][:idx+1]
    decisions={t for t,k,g in actions if k=='decision'}
    snap=np.empty(mj.mj_stateSize(io.m,SPEC))
    rows=data['rows'][:end-io.steps]
    for row in rows:
        if io.steps in decisions:t0=io.steps
        if (io.steps-t0)%10==0:io.net.buf.append(np.r_[io.d.qpos[:33],io.channels()].astype('f'))
        if io.steps==end-1:mj.mj_getState(io.m,io.d,snap,SPEC)
        io.d.ctrl[:]=row[io.m.nq:]
        mj.mj_step(io.m,io.d)
        io.steps+=1
        assert np.array_equal(io.d.qpos,row[:io.m.nq])
        assert np.array_equal(io.d.eq_active,service.active(io.m))
    assert io.steps==end
    ext=Path((ROOT/'EXTERNAL_ROOT').read_text().strip())/'evidence'/name
    ext.mkdir()
    folder.symlink_to(ext)
    with (ROOT/'external.tsv').open('a') as f:f.write(f'evidence/{name}\t{ext}\n')
    shutil.copytree(src.parent/'src',folder/'src')
    meta.update(end=end,actions=actions,prefix_of=sha(src),prefix_label=label)
    np.savez_compressed(folder/'segment.npz',summary=encode(meta),rows=rows,state=snap,buf=np.array(io.net.buf))
    print('verified prefix',label,name,end)
if __name__=='__main__':cut(sys.argv[1],int(sys.argv[2]),sys.argv[3])
