"""Serial, non-Home experiments from independently verified sealed prefixes."""
import argparse,copy,hashlib,json,time
import numpy as np
import offline
from live import ROOT,Plant,load,mj,verify
from test_search import render, read_hands
from brain import Brain,APPROACHES
from runtime import Session
from score33 import score

class Trace:
    def __init__(self):
        self.events=[]
        self.rows=[]
    def append(self,d):
        self.rows.append(np.concatenate((d.qpos,d.ctrl)))
    def note(self,t,event,**kw):
        if event=='observe':
            self.events.append([t,'link',kw['observation']['points'].get('link')])
            print(t,'vision',self.events[-1][-1])
            o=kw['observation']
            if t>=20630:
                print('mount',o['hands']['right']['xyz'].round(1),o['hands']['right']['load'].round(2),o['hands']['right']['flex'].round(3),{k:v.round(2) for k,v in o['points'].items() if k.startswith(('palm_', 'thumb_', 'span_', 'rack_', 'tool_'))})
                print('pad',o['points'].get('pad_face'),o['hands']['left']['flex'].round(4),o['palms']['left']['pad']);print('left',o['hands']['left']['xyz'].round(1),o['hands']['left']['load'].round(2),o['palms']['left']['link'],o['points'].get('motor'),o['points'].get('f2'))
                self.events.append([t,'sensor',o])
        if event in ('policy_cleanup','policy','decision','return','end','ik','edge','reject','blocked') or (event=='check' and kw['feedback']):
            if event=='decision':
                print(t,kw['phase'],np.round(kw['goal']['xyz'],1),np.round(kw['goal']['rot'],3))
            else: print(t,event,kw)
            self.events.append([t,event,kw])

def prepare(m,tag,phase,folder):
    mode='vision' if tag[-1]=='v' else 'fusion25'
    p=ROOT.parent/'n1_paircheck/runs_v323'/('pair'+tag[:2])/mode
    proto,log=offline.verify(p)
    assert proto['version']=='3.2.3' and proto['mode']==mode
    seed=proto['seed']
    source=hashlib.sha256((p/'seal.json').read_bytes()).hexdigest()
    events=list(map(json.loads,(p/'events.jsonl').read_text().splitlines()))
    dec=[e for e in log if e['event']=='decision']
    when=lambda name:next(e['ms'] for e in dec if e['phase']==name)
    start=when(phase)
    obs={e['ms']:e for e in events if e['event']=='observe'}
    trace=np.memmap(p/'states.bin','<f8','r',shape=(log[-1]['ms'],m.nq+m.nu))
    frames=sorted({t for t in set(obs)|{e['image'] for e in events if e['event']=='check'} if when('settle')<=t<start})
    warm=[e for e in events if e['event']=='net' and e['ms']<start][-9:]
    io=Plant(m,Trace(),mode,verify(mode,seed))
    cache=folder/args.destination/(source+'-'+str(start)+'.npz')
    spec=mj.mjtState.mjSTATE_INTEGRATION
    if not cache.exists():
        # Cache only the integration state immediately before the last
        # prefix step. Replay that last step too for exact sensor timing.
        samples=[]
        for i,row in enumerate(trace[:start-1]):
            while warm and warm[0]['ms']==i:
                np.testing.assert_allclose(warm.pop(0)['load'],io.channels()[:3])
                io.net.buf.append(np.r_[io.d.qpos[:33],io.channels()].astype('f'))
            io.d.ctrl[:]=row[m.nq:]
            mj.mj_step(m,io.d)
            assert np.array_equal(row[:m.nq],io.d.qpos)
            if i+1 in frames: samples.append([[*s.xyz,*s.R.ravel(),*s.flex,*s.load] for s in map(io.read,io.ids)])
        assert not warm
        state=np.empty(mj.mj_stateSize(m,spec))
        mj.mj_getState(m,io.d,state,spec)
        np.savez(cache,state=state,buf=np.array(io.net.buf),hands=samples)
    data=np.load(cache)
    mj.mj_setState(m,io.d,data['state'],spec)
    row=trace[start-1]
    io.d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,io.d)
    assert np.array_equal(row[:m.nq],io.d.qpos)
    io.net.buf.clear()
    io.net.buf.extend(data['buf'])
    io.steps=start
    io.transfer_origin=trace[when('clear_rest')-1,m.nq:][io.flex['right']].copy()
    b=Brain(seed)
    base=next(e for e in dec if e['phase']=='align')
    b.pick=np.array(base['goal']['xyz'])-APPROACHES[0]-b.bias-[8,0,-8]
    from goal_harness import Sample
    io.camera.start()
    try:
        for t,h in zip(frames,data['hands'],strict=True):
            hands={side:Sample(v[:3],v[3:12].reshape(3,3),v[12:15],v[15:]) for side,v in zip(io.ids,h)}
            o=render(io.camera,t,trace[t-1,:m.nq],hands)
            if t in obs:
                assert o.digest==obs[t]['observation']['digest']
                if t==when('settle'): b.move(o,'close',grip=.135)
                a=b.decide(o,'achieved')
                old=next(e for e in dec if e['ms']==t)
                assert a.phase==old['phase'],(a.phase,old['phase'])
                np.testing.assert_allclose(a.goal.xyz,old['goal']['xyz'],atol=1e-5)
            else: assert not b.monitor(o,a)
        assert render(io.camera,start,io.d.qpos,{k:io.read(k) for k in io.ids}).digest==obs[start]['observation']['digest']
    finally:
        io.camera.inbox.offer(None)
        io.camera.join()
    return io,b,seed,source,trace,when('reseat')

def run(m,tag,phase,cases,folder):
    initial,brain,seed,source,trace,end=prepare(m,tag,phase,folder)
    start=initial.steps
    for case in cases:
        assert case=='nopin' and seed==5
        resume_seated=True
        if resume_seated:case='guide'
        before=time.monotonic()
        rec=Trace()
        io=Plant(m,rec,initial.mode,verify(initial.mode,seed))
        mj.mj_copyData(io.d,m,initial.d)
        io.steps=start
        io.net.buf.extend(initial.net.buf)
        io.transfer_origin=initial.transfer_origin.copy()
        io.fixed_torso=case=='fixed'
        b=copy.deepcopy(brain)
        print(tag,case,start)
        if args.lane:
            import os
            print('lane',args.lane,'pid',os.getpid(),'started',time.time(),'seed',seed,'mode',initial.mode)
            b.lane=args.lane
        prefix=[]
        scoring_start=copy.copy(initial.d)
        if case in ('receive','assemble','yoke','guide'):
            # A continuous branch of the recorded online run. Rebuild the
            # network buffer and actual state, ignore all scoring fields.
            file=next(folder.glob(tag+'-cross_frame-online-fdbfbda220-1797471674847677000.npz'))
            assert hashlib.sha256(file.read_bytes()).hexdigest()=='de0eeaaaf35211a5291d87837c0cce4ca0e7971f2bdfa618e4dcf6cd5afa1e9a'
            archive=np.load(file)
            prefix=archive['rows']
            actions=json.loads(str(archive['summary']))['actions']
            decisions=[(t,a) for t,k,a in actions if k=='decision']
            assert decisions[-1][1]['stage']=='remove'
            pickup=actions
            if case in ('assemble','yoke','guide'):
                file=folder/'06f-cross_frame-receive-61ba04fc75-1797472621406922000.npz'
                assert hashlib.sha256(file.read_bytes()).hexdigest()=='730203377e61aa15c45da00ea8671e93a15a0f5a2b85498536121d020fac8dd4'
                later=np.load(file)
                actions=json.loads(str(later['summary']))['actions']
                decisions=[(t,a) for t,k,a in actions if k=='decision']
                assert decisions[-1][1]['phase']=='receive_draw'
                previous=prefix
                prefix=later['rows'][:decisions[-1][0]-start]
                assert np.array_equal(previous,prefix[:len(previous)])
            if case in ('yoke','guide'):
                frames=[v for _,k,v in actions if k=='sensor']
                file=folder/'06f-cross_frame-assemble-9b2baa5353-1797473360057262000.npz'
                assert hashlib.sha256(file.read_bytes()).hexdigest()=='01dbad7df78a9f538556aa62a8b58defd3f2b69890ea9e3793d8b7c6a82a7c47'
                later=np.load(file)
                actions=json.loads(str(later['summary']))['actions']
                decisions=[(t,a) for t,k,a in actions if k=='decision']
                decisions=decisions[:2+next(i for i,(t,a) in enumerate(decisions) if a['phase']=='fit_check')]
                previous=prefix
                prefix=later['rows'][:decisions[-1][0]-start]
                assert np.array_equal(previous,prefix[:len(previous)])
            if case=='guide':
                file=folder/'t57-sweep/06f-cross_frame-yoke-e2e2425135-1797475070418053000.npz'
                assert hashlib.sha256(file.read_bytes()).hexdigest()=='cdf2f46c90754f729ab7f0243f21acf9f70c38bba5ba07f2150d93c975f3b8e7'
                later=np.load(file)
                history=json.loads(str(later['summary']))['actions']
                goals=[(t,g) for t,k,g in history if k=='decision']
                when=next(t for t,g in goals if g['phase']=='fit_link_seat')
                previous=prefix
                prefix=later['rows'][:when-start]
                assert np.array_equal(previous,prefix[:len(previous)])
                t0=next(t for t,g in goals if g['phase']=='fit_link_preseat')
            else:t0=decisions[-2][0]
            spec=mj.mjtState.mjSTATE_INTEGRATION
            cache=folder/args.destination/(file.stem+'.resume.npz')
            cached=cache.exists()
            if cached:
                data=np.load(cache)
                io.net.buf.clear()
                io.net.buf.extend(data['buf'])
                mj.mj_setState(m,io.d,data['state'],spec)
            for j,row in enumerate(prefix):
                if cached and j!=len(prefix)-1:continue
                if j==len(prefix)-1 and not cached:
                    state=np.empty(mj.mj_stateSize(m,spec))
                    mj.mj_getState(m,io.d,state,spec)
                    import os
                    temp=cache.with_suffix('.'+str(os.getpid())+'.npz')
                    np.savez(temp,state=state,buf=np.array(io.net.buf))
                    temp.replace(cache)
                if start+j>=t0 and (start+j-t0)%10==0:
                    io.net.buf.append(np.r_[io.d.qpos[:33],io.channels()].astype('f'))
                io.d.ctrl[:]=row[m.nq:]
                mj.mj_step(m,io.d)
                assert np.array_equal(io.d.qpos,row[:m.nq])
            io.steps=start+len(prefix)
            assert io.steps==(when if case=="guide" else decisions[-1][0])
            prior=next(v for _,k,v in pickup if k=='link' and v)
            link=next(v for t,k,v in pickup if t==max(j for j,k,v in pickup if k=='link') and k=='link')
            assert prior[0]-link[0]>=15
            b.evidence['scrape']={'ms':io.steps,'observation':{'start':prior,'link':link}}
            b.stage='remove'
            b.phase='receive_begin'
            from receive import Receiver
            b.receiver=Receiver(io.steps,link)
            if case in ('assemble','yoke','guide'):
                if case=='assemble':frames=[v for _,k,v in actions if k=='sensor']
                b.guard=b.reviewing=b.edge=b.transfer=None
                b.held=b.loaded=False
                b.phase='receive_bite'
                rr=b.receiver
                rr.option=1
                rr.anchor=np.array(frames[-2]['hands']['left']['xyz'])
                rr.goal=np.array(decisions[-3][1]['goal']['xyz'])
                rr.rot=decisions[-2][1]['goal']['rot']
                rr.contact=rr.anchor[2]-rr.goal[2]>4
                rr.last=rr.goal-np.array([-16,9,22])
                from whole import BodyIK
                io.body=BodyIK(m,False,'left')
                io.body.left_goal=np.array(frames[2]['hands']['right']['xyz'])*.001+[-.045,-.12,.04]
            if case in ('yoke','guide'):
                from assembly33 import Fit
                b.receiver=None
                b.stage='motor'
                b.phase='fit_check'
                b.fit=Fit()
                b.fit.released=True
                # Recompute the same measured seat and retrieved print
                # from the prior sensor frames, not the examiner.
                from live import Camera
                cam=Camera(m)
                cam.start()
                try:
                    for t,g in decisions:
                        if g['phase'] not in ('receive_let_go','fit_over','fit_lower','fit_carry','fit_outside','fit_look'):continue
                        obs=next(v for j,k,v in actions if k=='sensor' and j==t)
                        o=render(cam,t,prefix[t-start-1,:m.nq],read_hands({'observation':obs}))
                        b.fit.remember(o)
                        if g['phase']=='fit_over':
                            b.fit.seat=o.search.shoes[0]
                            b.fit.motor=o.search.motors[0]
                        elif g['phase']=='receive_let_go':
                            candidates=[q for q in o.search.ivory if 775<q[2]<819 and abs(q[1]-link[1])<105 and link[0]-215<q[0]<link[0]-35 and q[0]<638]
                            b.evidence['remove']={'ms':t,'observation':{'link':min(candidates,key=lambda q:np.linalg.norm(q-link))}}
                finally:cam.inbox.offer(None);cam.join()
            if case=='guide':
                from goal_harness import rotation
                fit=b.fit
                b.stage='link'
                b.phase='fit_link_preseat'
                b.evidence['motor']={'ms':decisions[-1][0],'observation':{'seat':fit.seat}}
                io.yoke_origin=prefix[next(t for t,g in goals if g['phase']=='fit_link_lift')-start-1,m.nq:][io.flex['left']].copy()
                fit.route=args.lane
                fit.was_loaded=True
                fit.trials=[]
                fit.adjust=0
                fit.mount=fit.seat.copy()
                g=next(g['goal'] for t,g in goals if t==t0)
                fit.rot=np.asarray(g['rot'])
                fit.grip=rotation(fit.rot).T
                fit.goal=np.asarray(g['xyz'])-[0,0,26]
                fit.settle=fit.grip@(fit.mount-fit.goal)
                fit.pick_rot=np.asarray(next(g['goal']['rot'] for _,g in goals if g['phase']=='fit_link_lower'))
                fit.link=np.asarray(next(g['goal']['xyz'] for _,g in goals if g['phase']=='fit_link_hover'))+[8,34,-125]
                fit.extra=10
                fit.yaw=float(fit.pick_rot[2])
                fit.face=rotation([0,0,fit.yaw])@rotation([0,np.pi/2,0])
                fit.path=[dict(ms=t,left=v['hands']['left']) for t,k,v in history if k=='sensor' and t<=when][-6:]
                if resume_seated:
                    advanced=folder/'t61-tilt/06f-cross_frame-guide-5136c0d97c-1797475848289901000.npz'
                    sha=hashlib.sha256(advanced.read_bytes()).hexdigest()
                    assert sha=='78397298805d4355a2ae2cef34cec85dd1f196eab6ce47af189aedb0d9452336'
                    data=np.load(advanced)
                    old=json.loads(str(data['summary']))['actions']
                    views=[(t,g) for t,k,g in old if k=='decision']
                    cut=next(t for t,g in views if g['phase']=='fit_link_pinabove')
                    t0=next(t for t,g in views if g['phase']=='fit_link_view')
                    rec.events.append([io.steps,'verified_continuation',dict(path=str(advanced.relative_to(folder)),sha=sha,ms=cut-io.steps)])
                    cache=folder/args.destination/(advanced.stem+'.resume.npz')
                    tail=data['rows'][:cut-io.steps]
                    if cache.exists():
                        cached=np.load(cache)
                        io.net.buf.clear()
                        io.net.buf.extend(cached['buf'])
                        mj.mj_setState(m,io.d,cached['state'],spec)
                        io.steps=cut-1
                    for row in tail[io.steps-when:]:
                        if io.steps==cut-1:
                            state=np.empty(mj.mj_stateSize(m,spec))
                            mj.mj_getState(m,io.d,state,spec)
                            temp=cache.with_suffix('.'+str(os.getpid())+'.npz')
                            np.savez(temp,state=state,buf=np.array(io.net.buf))
                            temp.replace(cache)
                        if io.steps>=t0 and (io.steps-t0)%10==0:
                            io.net.buf.append(np.r_[io.d.qpos[:33],io.channels()].astype('f'))
                        io.d.ctrl[:]=row[m.nq:]
                        mj.mj_step(m,io.d)
                        io.steps+=1
                        assert np.array_equal(io.d.qpos,row[:m.nq])
                    fit.faces.extend(np.array(v['points']['pad_face']) for t,k,v in old if k=='sensor' and t<=cut and 'pad_face' in v['points'])
                    fit.path.extend(dict(ms=t,left=v['hands']['left']) for t,k,v in old if k=='sensor' and t<=cut)
                    assert io.steps==cut
                    b.phase='fit_link_view'
            rec.events.append([io.steps,'prefix',str(file.name)])
        if case=='original':
            rec.rows=trace[start:end]
            io.steps=end
        else:
            session=Session(io,rec,b,limit_ms=io.steps+args.milliseconds)
            session.last='achieved'
            if args.grasp or args.mounted or args.loaded or args.seated or args.backed or args.driven or args.second or args.approach:
                from continuing import continue_grasp
                continue_grasp(folder,io,b,rec,session,args.mounted,args.loaded,args.seated,args.backed,args.driven,args.second,args.approach,folder/args.destination)
                session.limit_ms=io.steps+args.milliseconds
                if args.check_resume:
                    print('resume_verified',io.steps,b.stage,b.phase,session.last,flush=True)
                    return
            if case in ('online','receive','assemble','yoke','guide'): b.select=session.high_level
            io.camera.start()
            try:
                while not session.end:
                    session.tick()
                    if session.move and session.start==io.steps and b.phase.startswith(('receive_verify','receive_let_go','scan','align','approach')):
                        print('visible',np.asarray(io.latest.search.ivory).round(1).tolist())
                    if session.move and session.start==io.steps and b.phase.startswith('fit_'):print('tray',io.latest.search.motors,io.latest.search.shoes)
                    if session.move and session.start==io.steps and b.edge:print('tracked',b.edge.tracked.round(1),b.edge.tracked_at)
                    if b.phase in ('reseat','reopen') or b.stage=='motor' and b.phase=='approach':
                        break
            finally:
                session.cancel_prefetch()
                io.camera.inbox.offer(None)
                io.camera.join()
        wall=time.monotonic()-before
        if not len(rec.rows):
            print('No physical step')
            continue
        if case=='guide':
            rec.events.append([start,'verified_prefix',{'path':str(file.relative_to(folder)),'ms':len(prefix)}])
        elif len(prefix):rec.rows=np.concatenate((prefix,np.asarray(rec.rows)))
        if case=='guide':
            # Keep controls without assigning a partial score. Full
            # accumulated trajectory is replayed when retrieval is plausible.
            a=np.array([])
            summary={"diagnostic":True,"deferred":True}
        else:
            summary,a=score(m,scoring_start,rec.rows)
        summary.update(control_times=dict(session.times) if case!='original' else {},tag=tag,case='nopin',source=source,build=hashlib.sha256((ROOT/'SHA256SUMS').read_bytes()).hexdigest(),start=start,action_start=cut,end=io.steps,wall=wall,actions=rec.events)
        print(json.dumps({k:v for k,v in summary.items() if k!='actions'}))
        out=folder/args.destination
        out.mkdir(exist_ok=True)
        name=out/(tag+'-'+phase+'-'+'nopin'+'-'+summary['build'][:10]+'-'+str(time.time_ns())+'.npz')
        np.savez(name,summary=json.dumps(summary,default=lambda a:a.tolist()),stats=a,rows=rec.rows)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('tags',nargs='+')
    parser.add_argument('--phase',default='cross_frame')
    parser.add_argument('--cases',default='nopin')
    parser.add_argument('--lane',default='',choices=('clear','tilt','sweep'))
    parser.add_argument('--destination',default='.')
    cut=parser.add_mutually_exclusive_group()
    cut.add_argument('--approach',action='store_true')
    cut.add_argument('--second',action='store_true')
    cut.add_argument('--driven',action='store_true')
    cut.add_argument('--backed',action='store_true')
    cut.add_argument('--seated',action='store_true')
    cut.add_argument('--loaded',action='store_true')
    cut.add_argument('--mounted',action='store_true')
    cut.add_argument('--grasp',action='store_true')
    parser.add_argument('--milliseconds',type=int,default=35000)
    parser.add_argument('--check-resume',action='store_true')
    args=parser.parse_args()
    if args.check_resume and not args.approach:parser.error('--check-resume requires --approach')
    assert args.tags==['06f'] and args.lane=='tilt' and args.cases=='nopin' and args.phase=='cross_frame'
    assert args.destination.isidentifier()
    folder=ROOT/'evidence'
    folder.mkdir(exist_ok=True)
    m=load()
    for tag in args.tags:run(m,tag,args.phase,args.cases.split(','),folder)
