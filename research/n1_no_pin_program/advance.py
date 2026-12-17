"""Development continuation. Write only new controls and the verified predecessor hash."""
from pathlib import Path
import json,sys,hashlib,time
import numpy as np
from live import Plant,load,verify,ROOT,mj
from runtime import Session
from brain import Brain
from assembly33 import Fit
from post import Post
from palm import Palm
from fastener import Fastener
from whole import BodyIK

ARCH=ROOT/'evidence'
START=211841
SEALED='aa4b3e8dc7c4d7cebc8efa0eab4dfc4978d9b15083f13d6d56ccbcb31f4f25df'
SPEC=mj.mjtState.mjSTATE_INTEGRATION
def sha(f):
    with f.open('rb') as fp:return hashlib.file_digest(fp,'sha256').hexdigest()
def encode(data):
    return json.dumps(data,default=lambda x:x.tolist(),ensure_ascii=False)
class Log:
    def __init__(self):
        self.rows=[]
        self.events=[]
    def append(self,d):
        self.rows.append(np.r_[d.qpos,d.ctrl])
    def note(self,t,k,**data):
        if k=='system0':
            self.events.append((t,k,data))
            return
        if k=='observe':
            o=data['observation']
            self.events.append((t,'sensor',o))
            for hand,h in o['hands'].items():
                print(hand,np.round(h['xyz'],2),np.round(h['load'],2),np.round(h['flex'],4))
            print('visible',{k:np.round(v,2) for k,v in o['points'].items() if k.startswith(('palm','thumb_on','screw','tool'))})
        if k in ('policy','decision','return','end','reject','ik','blocked','check') and (k!='check' or data['feedback']):
            self.events.append((t,k,data))
            print(t,k,data if k!='decision' else (data['phase'],np.round(data['goal']['xyz'],2),np.round(data['goal']['rot'],3)),flush=True)

import pad_service as service
class Arm(Plant):
    def advance(self):
        # Integration right before the final step plus controller observations.
        if not hasattr(self,'snapshot'):
            self.snapshot=np.empty(mj.mj_stateSize(self.m,SPEC))
        mj.mj_getState(self.m,self.d,self.snapshot,SPEC)
        super().advance()
        assert np.array_equal(self.d.eq_active,service.active(self.m))

def restore(io,session,b,src='u09'):
    archive=ARCH/src
    path=next(archive.glob('06f-*.npz')) if src=='u09' else archive/'segment.npz'
    parent=sha(path)
    data=np.load(path)
    meta=json.loads(str(data['summary']))
    if src=='u09':
        assert parent==SEALED and meta['end']==START
        saved=np.load(archive/('resume-'+SEALED+'.npz'))
        first=next(v for t,k,v in meta['actions'] if k=='sensor' and t==142844)
        park=next(v for t,k,v in meta['actions'] if k=='sensor' and t==204061)
        base=first['points']['palm_face']
        passive=np.array(park['hands']['right']['xyz'])*.001+[-.095,-.04,.005]
    else:
        saved=data
        base=meta['base']
        if src=='f07':base=next(v['points']['palm_face'] for t,k,v in meta['actions'] if k=='sensor' and 'palm_face' in v['points'])
        passive=np.array(meta['passive'])
    rows=data['rows']
    mj.mj_setState(io.m,io.d,saved['state'],SPEC)
    io.net.buf.clear()
    io.net.buf.extend(saved['buf'])
    io.steps=meta['end']-1
    io.ctrl[:]=rows[-1,io.m.nq:]
    if meta["end"]>service.AT:service.configure(io.m)
    mj.mj_step(io.m,io.d)
    io.steps+=1
    assert round(io.d.time*1000)==io.steps and np.array_equal(io.d.qpos,rows[-1,:io.m.nq])
    if src=="x04":
        assert parent==service.PARENT
        event=service.attach(io.m,io.d,save=True)
    else:
        event=meta['program_install']
        assert event==json.loads((service.ROOT/'event.json').read_text())
    assert np.array_equal(io.d.eq_active,service.active(io.m))
    actions=meta['actions']
    last=next(i for i,(t,k,g) in enumerate(actions) if t==io.steps and k=='return')
    g=next(g for t,k,g in reversed(actions[:last]) if k=='decision')
    session.stream.recent.extend(meta.get('input_stream',[]))
    session.stream.recent.extend(ev['sample'] for t,k,ev in actions[:last] if k=='system0')
    session.seq=g['seq']
    session.last=actions[last][2]['reason']
    b.phase=g['phase']
    b.stage=g['stage']
    if src=='u09':assert (b.phase,session.last,b.stage)==('fit_fast_turn','achieved','seat5')
    b.fit=Fit()
    b.fit.post=Post(None,[])
    p=b.fit.post.palm=Palm(np.array(base))
    f=p.fast=Fastener(p.base)
    f.second=b.stage not in ('seat0','tight0','seat1','tight1')
    f.next_route=True
    if b.stage in ("seat2","seat3") and b.phase in ('fit_fast_view','fit_fast_gate'):
        # Recover the previous rack estimate from a verified visual decision.
        from chain import history
        files=history(src)
        prior=next(x for x in files if x.parent.name=="i05")
        record=json.loads(str(np.load(prior)["summary"]))
        f.rack=np.array(next(g["feedback"]["estimated_end"] for t,k,g in record["actions"] if k=="policy" and "estimated_end" in g["feedback"]))
        f.seen=[x for t,k,g in actions if k=="sensor" for x in g["points"].get("rack_heads",[])]
    if b.stage=='load' and b.phase.startswith('fit_load_return'):
        from chain import source
        tray=np.load(source('rload1'))
        plan=json.loads(str(tray['summary']))
        f.tray=np.array(next(g['points']['weight'] for t,k,g in plan['actions'] if k=='sensor' and 'weight' in g['points'] and abs(g['points']['weight'][2]-800)<2 and g['points']['weight'][1]<-120))
    f.last_target=g["goal"]["xyz"]
    f.close=g['goal']['grip']
    f.R=g['goal']['rot']
    f.angle=g['goal']['aux'].get('opposition',[.45])[0]
    io.body=BodyIK(io.m,False,'left')
    io.body.stationary=True
    io.body.left_goal=passive
    if b.stage in ('seat0','seat1','seat2','seat3') and b.phase in ('fit_fast_view','fit_fast_gate') and max(abs(io.read('left').load))<.1:
        from neutral import Center
        c=Center(io.m)
        c.tray=b.stage in ("seat2","seat3")
        if b.stage=='seat1' or (b.stage in ('seat2','seat3') and io.read('left').xyz[1]<520) or io.d.qpos[c.ids[10]]<-5.8:
            def center():
                io.body=c
                return c.waypoint(io.d.qpos[:33].copy())
            f.center=center
    print('verified',io.steps,b.phase,b.stage,session.last)
    return dict(program_install=event,parent=parent,source=src,base=base,passive=passive,start=io.steps,input_stream=list(session.stream.recent))
def main(label,src):
    folder=ARCH/label
    assert label.isidentifier() and src.isidentifier() and folder.is_dir()
    rec=Log()
    proto=verify('fusion25',5)
    io=Arm(load(),rec,'fusion25',proto)
    b=Brain(5)
    session=Session(io,rec,b)
    meta=restore(io,session,b,src)
    session.limit_ms=io.steps+35000
    b.select=session.high_level
    io.camera.start()
    before=time.monotonic()
    try:
        while session.end is None:session.tick()
    finally:
        session.cancel_prefetch()
        io.camera.inbox.offer(None)
        io.camera.join()
        meta.update(base=b.fit.post.palm.fast.base,end=io.steps,wall=time.monotonic()-before,build=sha(ROOT/'SHA256SUMS'),actions=rec.events)
        assert meta['end']-meta['start']==len(rec.rows)
        if rec.rows:
            np.savez_compressed(folder/'segment.npz',summary=encode(meta),rows=rec.rows,state=io.snapshot,buf=np.array(io.net.buf))
        else:(folder/'rejected.json').write_text(encode(meta))
        print('sealed',meta['end'],meta['wall'])
if __name__=='__main__':main(*sys.argv[1:])
