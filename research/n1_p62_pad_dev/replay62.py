"""Offline replay of exact archived cuts. No claims, scoring or video rendering."""
import argparse
from audit_io import Path,load,json,np,digest,mj
from pad_fixture import NAME,replay,SPEC

def blocks(root,meta,start,end,width):
    parts=meta['prefix']+meta['segments']
    t=parts[-1]['t']+parts[-1]['rows']
    parts.append(dict(source=meta['tail'],sha256=meta['tail_sha256'],t=t,rows=meta['end']-t))
    cursor=0
    for item in parts:
        t=item['t']
        if cursor!=t:raise ValueError('non-contiguous cut')
        cursor=t+item['rows']
        if cursor<start or t>=end:continue
        path=root/item['source']
        if digest(path)!=item['sha256']:raise ValueError(path)
        rows=(np.memmap(path,'<f8','r').reshape(-1,width) if path.suffix=='.bin' else np.load(path)['rows'])
        if rows.shape[1]!=width or len(rows)<item['rows']:raise ValueError(path)
        i=max(start-t-1,0)
        yield t+i+1,rows[i:min(cursor,end)-t]
    if cursor!=meta['end']:raise ValueError('missing tail')

def export(root,start,end,out,physics=False):
    meta=json.loads((root/'index.json').read_text())
    if not 1<=start<=end<=meta['end']:raise ValueError('invalid interval')
    m=load(root)
    packet=root/'p62-tilt/pad_install.npz'
    if digest(packet)!=meta['pad_sha256']:raise ValueError('pad event digest')
    event=np.load(packet)
    when=int(event['ms'])
    if when!=meta['install'][0]['ms']:raise ValueError('pad timestamp')
    width=m.nq+m.nu
    if out:
        out.mkdir(parents=True,exist_ok=False)
        states=np.lib.format.open_memmap(out/'states.npy','w+',dtype='<f8',shape=(end-start+1,width))
    if physics:
        d=mj.MjData(m)
        mj.mj_resetDataKeyframe(m,d,m.key("home").id)
        mj.mj_forward(m,d)
    cursor=1 if physics else start
    for t,rows in blocks(root,meta,cursor,end,width):
        if cursor!=t:raise ValueError('interval discontinuity')
        if physics:
            for i,row in enumerate(rows,t):
                if i==when+1:
                    if replay(m,d,event)!=meta['install'][0]:raise ValueError('fixture mismatch')
                d.ctrl[:]=row[m.nq:]
                mj.mj_step(m,d)
                if not np.array_equal(d.qpos,row[:m.nq]):raise ValueError(f'physics diverged at {i}')
        if out and t+len(rows)>start:
            off=max(start-t,0)
            states[t+off-start:t+len(rows)-start]=rows[off:]
        cursor+=len(rows)
    if cursor!=end+1:raise ValueError('short interval')
    info=dict(start_ms=start,end_ms=end,rows=end-start+1,nq=m.nq,nu=m.nu,
              format='post-step qpos followed by ctrl, 1 ms per row, float64',
              program_install=meta['install'][0],first_post_event_ms=when+1,
              pad_active_at_start=start>when,model='dependencies/Maker.mjb',
              pad_packet='p62-tilt/pad_install.npz',index_sha256=digest(root/'index.json'),
              development_only=True,physics_reintegrated=physics)
    if out:
        states.flush()
        info['sha256']=digest(out/'states.npy')
        (out/'interval.json').write_text(json.dumps(info,indent=2))
    print(json.dumps(info))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('--start',type=int,default=804933)
    parser.add_argument('--end',type=int,default=831313)
    parser.add_argument('--out',type=Path,help='Export a contiguous view to a new directory')
    parser.add_argument('--physics',action='store_true',help='Reintegrate from Home and assert every post-step joint, synchronizing the pad event')
    export(**vars(parser.parse_args()))
