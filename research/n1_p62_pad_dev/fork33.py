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
        if event=='task_observation':self.events.append([t,event,copy.deepcopy(kw['record'])])
        if event=='request':self.events.append([t,event,copy.deepcopy(kw)])
        if event=='pin_sample':self.events.append([t,event,kw])
        if event=='observe':
            self.events.append([t,'link',kw['observation']['points'].get('link')])
            print(t,'vision',self.events[-1][-1])
            o=kw['observation']
            self.events.append([t,'proof',dict(image=kw['image'],digest=o['digest'],evidence=copy.deepcopy(kw['evidence']))])
            if t>=20630:
                print('left',o['hands']['left']['xyz'].round(1),o['hands']['left']['load'].round(2),o['palms']['left']['link'],o['points'].get('motor'),o['points'].get('f2'))
                self.events.append([t,'sensor',o])
        if event in ('system0_result','policy_cleanup','policy','decision','return','end','ik','edge','reject','blocked') or (event=='check' and kw['feedback']):
            if event=='decision':
                print(t,kw['phase'],np.round(kw['goal']['xyz'],1),np.round(kw['goal']['rot'],3))
            elif event!='system0_result':print(t,event,{k:v for k,v in kw.items() if k!='system0'})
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
    cache=folder/(source+'-'+str(start)+'.npz')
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
        reverse=case=='reverse'
        tote=case=='tote' or reverse
        draw=case=='draw'
        rescue=case=='rescue' or draw
        across=case=='across'
        hole4=case=='hole4'
        inside=case=='inside'
        boxload=case=='boxload'
        unlock=case=='unlock'
        handhold=case=='handhold' or unlock
        receiveblock=case=='receiveblock' or handhold
        freeleft=case=='freeleft' or receiveblock
        pushrear=case=='pushrear' or freeleft
        loadtrial=case=='loadtrial' or pushrear or boxload
        seatu=case=='seatu' or loadtrial
        restack=case=='restack' or seatu
        lastout=case=='lastout' or restack
        lastbrace=case=='lastbrace' or lastout
        finalpair=case=='finalpair' or lastbrace
        guidecap=case=='guidecap' or finalpair
        innerlast=case=='innerlast' or guidecap
        regrip=case=='regrip' or innerlast
        fixture=case=='fixture' or regrip or inside
        endcarry=case=='endcarry' or fixture
        endgrip=case=='endgrip' or endcarry
        endplate=case=='endplate' or endgrip
        plumb2=case=='plumb2' or endplate
        plate2=case=='plate2' or plumb2
        adjust2=case=='adjust2' or plate2
        torque2=case=='torque2' or adjust2
        inner1=case=='inner1' or torque2
        rethread=case=='rethread' or inner1
        torque1=case=='torque1' or rethread
        align1=case=='align1' or torque1
        tighten1=case=='tighten1' or align1
        park2=case=='park2' or tighten1
        grip2=case=='grip2' or park2
        clear2=case=='clear2' or grip2
        fourth=case=='fourth' or clear2 or hole4
        hole3=case=='hole3' or fourth
        cross3=case=='cross3' or hole3
        third=case=='third' or cross3
        dropf=case=='dropf' or third
        casef=case=='casef' or dropf
        retake=case=='retake' or casef
        settlef=case=='settlef' or retake
        upright=case=='upright' or settlef
        deliver=case=='deliver' or upright
        liftf=case=='liftf' or deliver or across
        late=case=='late' or liftf
        engage=case=='engage' or late
        aim=case=='aim' or engage or rescue
        index=case=='index' or aim
        flank=case=='flank' or index
        second=case=='second' or flank
        other=case=='other' or second
        turn=case=='turn' or other
        drill=case=='drill' or turn
        land=case=='land' or drill
        bolts=case=='bolts' or tote or land
        tower=case=='tower' or bolts
        digits=case=='digits' or tower
        palm=case=='palm' or digits
        foot=case=='foot' or palm
        dock=case=='dock' or foot
        hang=case=='hang' or dock
        pivot=case=='pivot' or hang
        orient=case=='orient' or pivot
        patch=case=='patch' or orient
        finish=case=='finish' or patch
        carry=case=='carry' or finish
        ledge=case=='ledge' or carry
        pin=case=='pin' or ledge
        if pin:case='guide'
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
            cache=(folder/(file.stem+'.resume.npz')).resolve()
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
            b.development_context={}
            b.development_context['scrape']={'ms':io.steps,'observation':{'start':prior,'link':link}}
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
                            b.development_context['remove']={'ms':t,'observation':{'link':min(candidates,key=lambda q:np.linalg.norm(q-link))}}
                finally:cam.inbox.offer(None);cam.join()
            if case=='guide':
                from goal_harness import rotation
                fit=b.fit
                b.stage='link'
                b.phase='fit_link_preseat'
                b.development_context['motor']={'ms':decisions[-1][0],'observation':{'seat':fit.seat}}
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
                if pin:
                    def advance_branch(rel,expected,until,last):
                        origin=io.steps
                        advanced=folder/rel
                        sha=hashlib.sha256(advanced.read_bytes()).hexdigest()
                        assert sha==expected
                        data=np.load(advanced)
                        old=json.loads(str(data['summary']))['actions']
                        views=[(t,g) for t,k,g in old if k=='decision']
                        cut=next(t for t,g in views if (until(g) if callable(until) else g['phase']==until))
                        t0=max(t for t,g in views if t<cut and g['phase']==last)
                        rec.events.append([io.steps,'verified_continuation',dict(path=str(advanced.relative_to(folder)),sha=sha,ms=cut-io.steps)])
                        cache=folder/(advanced.stem+('.'+str(cut) if rel.startswith('t118-') or until in ('fit_fast_shift','fit_tool_pair_next_free','fit_fast_gate','fit_fast_payload_scan') else '')+'.resume.npz')
                        if not cache.exists() and (advanced.parent/'run.log').exists() and advanced.parent.is_symlink():
                            dest=advanced.parent.resolve().parent/'resume'
                            dest.mkdir(exist_ok=True)
                            if not cache.is_symlink():cache.symlink_to(dest/cache.name)
                        cache=cache.resolve()
                        tail=data['rows'][:cut-io.steps]
                        if cache.exists():
                            cached=np.load(cache)
                            io.net.buf.clear()
                            io.net.buf.extend(cached['buf'])
                            mj.mj_setState(m,io.d,cached['state'],spec)
                            io.steps=cut-1
                        for row in tail[io.steps-origin:]:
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
                        fit.path.extend(dict(ms=t,left=v['hands']['left']) for t,k,v in old if k=='sensor' and t<=cut)
                        assert io.steps==cut
                        b.journal.resume(b,old,origin,cut)
                        return old,views,cut
                    advance_branch('t61-tilt/06f-cross_frame-guide-5136c0d97c-1797475848289901000.npz','78397298805d4355a2ae2cef34cec85dd1f196eab6ce47af189aedb0d9452336','fit_link_pinabove','fit_link_view')
                    b.phase='fit_link_view'
                    if ledge:
                        old,views,cut=advance_branch('t72-clear/06f-cross_frame-pin-a21c9eddfa-1797478510273463000.npz','4b39fd1448dae420ccdadccc539d230d9c0ed7e59f1d61ece01c033fd0e55530','fit_link_pinabove','fit_link_pinsee')
                        b.phase='fit_link_pinsee'
                        b.stage='pin'
                        policy=next(v for _,k,v in old if k=='policy')
                        fit.edge_x=policy['feedback']['edge']
                        fit.pin=np.array(policy['feedback']['axis'])
                        fit.estimate=np.array(next(g['goal']['xyz'] for _,g in views if g['phase']=='fit_link_pinsee'))-[0,0,115]
                        fit.tries=1
                        fit.twist=0.
                        fit.pre=fit.squeeze=[-.19]*3
                        fit.rot=np.zeros(3)
                        fit.strategy=policy['index']
                    if carry:
                        old,views,cut=advance_branch('t75-clear/06f-cross_frame-pin-30acea2748-1797478968409746000.npz','5c02749c8edc43fc542ab8aef3f2e09ee913affe809387f7c6409ab404c1e322','fit_link_pinlook','fit_link_pinup')
                        b.phase='fit_link_pinup'
                        lift=next(g['goal'] for t,g in views if g['phase']=='fit_link_pinup')
                        fit.twist=fit.clamp=lift['aux']['opposition'][0]
                        fit.rot=np.array(lift['rot'])
                        fit.pre=fit.squeeze=lift['grip']
                        fit.grip_time=next(t for t,g in views if g['phase']=='fit_link_pinlift')
                        prev=next(v for _,k,v in old if k=='policy')
                        fit.pin=np.asarray(prev['feedback']['pin'])
                        fit.heading=prev['feedback']['yaw']
                    if finish:
                        fit.bore=fit.mount+[0,0,43]
                        def ready(g):
                            return g['phase']=='fit_link_pinprobe' and g['goal']['xyz'][0]-fit.bore[0]>-35
                        old,views,cut=advance_branch('t80-tilt/06f-cross_frame-pin-7a5fc5449a-1797479687218872000.npz','e801d5f374f43f833dbf95b4c2de243b4ca29d1a4df08d14d7147f4ac4383527',ready,'fit_link_pinprobe')
                        b.phase='fit_link_pinprobe'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.first=np.array(prior['xyz'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.rot=np.array(prior['rot'])
                        fit.depth=fit.first[0]-fit.bore[0]
                        fit.attempts=fit.path[-5:]
                        fit.adjustment=fit.first-fit.bore-[fit.depth,0.,0.]
                        fit.feed=0
                    if patch:
                        old,views,cut=advance_branch('t84-tilt/06f-cross_frame-pin-e3d8a86c36-1797480392110133000.npz','21254461fa4d131f13432a6c66926a3852738165aec5bfd5f26646e15c73e7bc','fit_link_pinreview','fit_link_pinfreehand')
                        b.phase='fit_link_pinfreehand'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.pre=fit.squeeze=prior['grip']
                        fit.push_history=[dict(ms=t,pos=g['hands']['left']['xyz'],pads=g['hands']['left']['load']) for t,k,g in old if k=='sensor' and t<=cut][-8:]
                    if orient:
                        old,views,cut=advance_branch('t86-tilt/06f-cross_frame-pin-e3b1210442-1797480753612738000.npz','31440f5c852c7ef7679c85814628566533fdb3d566dead8b332232b9f19867ae',lambda g:g['phase']=='fit_link_pinpadcheck' and g['goal']['speed']>100,'fit_link_pinpadcheck')
                        b.phase='fit_link_pinpadcheck'
                        b.stage='pad'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.hold=fit.squeeze=prior['grip']
                        fit.passes=0
                        fit.patch=np.array(next(g['goal']['xyz'] for t,g in views if g['phase']=='fit_link_pinpadroute'))+[106,56,-105]
                    if pivot:
                        old,views,cut=advance_branch('t89-clear/06f-cross_frame-pin-6968218ee0-1797481383563736000.npz','497eb4714e213c05364b9bc235c01a520b0df4a0841da580fe6b439907c02959','fit_link_pinpadreview','fit_link_pinpadwatch')
                        b.phase='fit_link_pinpadwatch'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                        fit.spot=np.array(next(g['goal']['xyz'] for t,g in views if g['phase']=='fit_link_pinpadpark'))-[0,0,1]
                        fit.aim=fit.mount+[0.,-17.3314,99.4494]
                        fit.look=(.52,1.09)
                    if hang and not dock:
                        old,views,cut=advance_branch('t91-tilt/06f-cross_frame-pin-cf9acb7288-1797481648713838000.npz','00d0bf113f0b1ac34effef1af290063ba02367b9efd1c885253b1936d475e18f','fit_link_pinpadhold','fit_link_pinpadpivot')
                        b.phase='fit_link_pinpadpivot'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                    if dock:
                        old,views,cut=advance_branch('t95-tilt/06f-cross_frame-pin-144df4208d-1797482239815737000.npz','d7338992a78d9d45f9ba9bf0029a15b91b684dc16a036eeeb4564e69f2f40c58','fit_link_pinpadover','fit_link_pinpadcarry')
                        b.phase='fit_link_pinpadcarry'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                        fit.tabmid=rotation([0,0,-fit.twist/2])@np.array([15.6,-5.06,-18.49])
                    if foot:
                        old,views,cut=advance_branch('t98-tilt/06f-cross_frame-pin-d8ad458feb-1797482504507608000.npz','583d3559d2f6e351dc6579481cc2bdc1062dbb4d03763114be777b58417377f0','fit_link_pinpadhold','fit_link_pinpadstraight')
                        b.phase='fit_link_pinpadstraight'
                        b.stage='straighten'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                        fit.bend=0.
                    if palm:
                        old,views,cut=advance_branch('t104-tilt/06f-cross_frame-pin-819e3478c1-1797483346037174000.npz','0591fff5b73c3fcef25236ae2f17c74503a89a859593d8614b2a8566ed9b8e9c','fit_link_pinpadshoehold','fit_link_pinpadshoelift')
                        b.phase='fit_link_pinpadshoelift'
                        b.stage='f2'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                        fit.footpinch=np.array(next(g['goal']['xyz'] for t,g in views if g['phase']=='fit_link_pinpadshoegrip'))
                    if digits:
                        old,views,cut=advance_branch('t107-tilt/06f-cross_frame-pin-c7ee6dab95-1797483685554271000.npz','caf505933df876c73af199b4097fe29aa70bf98de4dfa95ffae75471666fd70d','fit_link_pinpadshoehold','fit_link_pinpadshoecheck')
                        b.phase='fit_link_pinpadshoecheck'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.rot=np.array(prior['rot'])
                        fit.twist=prior['aux']['opposition'][0]
                        fit.squeeze=prior['grip']
                        fit.deck=np.array(next(g['feedback']['palm'] for t,k,g in old if k=='policy'))
                    if tower:
                        old,views,cut=advance_branch('t112-clear/06f-cross_frame-pin-003c9da35b-1797484384365353000.npz','749b666257022bae582f86a8a3f4c6b54eb6c2a00676b1c788074901580aa4c0','fit_link_pinpadshoedigitcarry','fit_link_pinpadshoedigitlift')
                        b.phase='fit_link_pinpadshoedigitlift'
                        b.stage=fit.which='thumb'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.digit_frame=rotation(prior['rot'])
                        fit.spread=prior['aux']['opposition'][1]
                        fit.fingers=prior['grip']
                        fit.inside=np.array(next(g['goal']['xyz'] for t,g in views if g['phase']=='fit_link_pinpadshoedigitgrip'))
                        fit.component=fit.inside-[-6.4,8.9,31.8]
                        fit.pitch=-.988
                    if bolts:
                        old,views,cut=advance_branch('t115-tilt/06f-cross_frame-pin-cb7269a60e-1797484643272500000.npz','755f9f711ef3b9627557aaccb05fea7da6eb91482d8d1573e767e9b06512cce9','fit_link_pinpadshoedigitlook','fit_link_pinpadshoedigitwithdraw')
                        b.phase='fit_link_pinpadshoedigitwithdraw'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.fingers=prior['grip']
                        fit.socket=fit.deck+[0,-36,0]
                    if tote:
                        old,views,cut=advance_branch('t118-clear/06f-cross_frame-pin-3d94b25356-1797484983888931000.npz','ed7d4f987dd81de4213e6f3d28b2a1c37b020f7ea7533aa234bf3a590c9fb0d1','fit_link_pinpadshoedigitboltgrip' if reverse else 'fit_link_pinpadshoedigitboltwait','fit_link_pinpadshoedigitboltclose' if reverse else 'fit_link_pinpadshoedigitboltreach')
                        b.phase='fit_link_pinpadshoedigitboltclose' if reverse else 'fit_link_pinpadshoedigitboltreach'
                        b.stage='seat4'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        fit.tool_R=rotation(prior['rot'])
                        fit.bolt_grip=prior['grip']
                        if reverse:fit.aim=np.array(prior['xyz'])
                        fit.bolt_yaw=prior['aux']['opposition'][0]
                    if land:
                        old,views,cut=advance_branch('t122-tilt/06f-cross_frame-pin-5b31f5c441-1797485321501627000.npz','07ece64b8b21b256097b947aefb68f8f38549ed7e94c3d0a7fefb374f7ea0b7d','fit_fast_install','fit_fast_above')
                        b.phase='fit_fast_above'
                        b.stage='seat4'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        from fastener import Fastener
                        q=fit.hardware=Fastener(fit.deck)
                        q.angle=prior['aux']['opposition'][0]
                        q.wrist=prior['rot']
                        q.close=prior['grip']
                        q.tcp=np.array(prior['xyz'])+[8,7,-12]
                    if drill:
                        old,views,cut=advance_branch('t123-clear/06f-cross_frame-pin-db41080347-1797485393461006000.npz','2a72567530b4b6fecd14e0288a7a50cf6ef5cfc5e7b0c9f7d8ab26955a8c34de','fit_fast_check','fit_fast_open_tip')
                        b.phase='fit_fast_open_tip'
                    if turn:
                        old,views,cut=advance_branch('t125-tilt/06f-cross_frame-pin-7ce4c82511-1797485552316809000.npz','fb6a08eb41be427330496487a5d1948e763d62fc9222a9a57788e4dbd35a5ad3','fit_tool_pair_fit','fit_tool_pair_brace')
                        b.phase='fit_tool_pair_brace'
                        b.stage='tight4'
                        from driver import Driver
                        j=q.driver=Driver(fit.deck)
                        q.cap=np.median([v['points']['tool_cap'] for t,k,v in old if k=='sensor' and t<cut and 'tool_cap' in v['points']],0)
                        j.head=np.array(next(v['feedback']['probe'] for t,k,v in old if k=='policy'))
                        j.brace=np.array(next(g['goal']['xyz'] for t,g in reversed(views) if t<cut))
                        j.rot=np.array(next(g['goal']['rot'] for t,g in views if g['phase']=='fit_tool_engage'))
                    if second:
                        old,views,cut=advance_branch('t138-tilt/06f-cross_frame-pin-15228a1f67-1797486861494484000.npz','6df6c378d7a617379dbc9366a6b95676c8c39eef44b7334a6dd295b06853aece','fit_fast_escape','fit_tool_pair_park')
                        b.phase='fit_tool_pair_park'
                    elif other:
                        old,views,cut=advance_branch('t126-tilt/06f-cross_frame-pin-e789260472-1797485657850784000.npz','371f8e1cb1c5903f54621abc169ddc10ca355342ab265b0777c2078161c1438a','fit_fast_escape','fit_tool_pair_park')
                        b.phase='fit_tool_pair_park'
                    if flank:
                        old,views,cut=advance_branch('t139-tilt/06f-cross_frame-pin-167b3a7f9b-1797487068917257000.npz','a542df04781e97119d79a6ef5e624edd0d371b08978178854fe778245d5d389b','fit_fast_unwind_above','fit_fast_unwind_high')
                        b.phase='fit_fast_unwind_high'
                        b.stage='seat5'
                        q.second=True
                        del q.driver
                    if index:
                        old,views,cut=advance_branch('t143-tilt/06f-cross_frame-pin-b95e312738-1797487461425556000.npz','7a38ad8919c82de7d1748c9434657643c42be8ce07bc822b2dd76a7bf18f9af5','fit_fast_unwind_install','fit_fast_unwind_above')
                        b.phase='fit_fast_unwind_above'
                        q.angle2=-.12
                    if aim:
                        old,views,cut=advance_branch('t148-tilt/06f-cross_frame-pin-af63778e08-1797487943696448000.npz','413d30cb8f9c309b743cdf14be868126f5e808d6234121b2194a6b8546891224','fit_fast_unwind_head','fit_fast_unwind_index')
                        b.phase='fit_fast_unwind_index'
                        q.index=next(g['goal']['aux']['product'][3] for t,g in reversed(views) if t<cut)
                    if engage:
                        old,views,cut=advance_branch('t152-tilt/06f-cross_frame-pin-ec1ea0fe13-1797488154632224000.npz','a98848100df486973098ab6a13076664995a583b6532e81efe284b0454a287c2','fit_tool_pair_next_forward','fit_tool_pair_next_off')
                        b.phase='fit_tool_pair_next_off'
                    if rescue:
                        old,views,cut=advance_branch('t152-tilt/06f-cross_frame-pin-ec1ea0fe13-1797488154632224000.npz','a98848100df486973098ab6a13076664995a583b6532e81efe284b0454a287c2','fit_tool_pair_next_free','fit_tool_pair_next_release')
                        b.phase='fit_tool_pair_next_release'
                        b.stage='tight5'
                    if draw:
                        old,views,cut=advance_branch('t160-tilt/06f-cross_frame-pin-61ffcfeb75-1797488834566956000.npz','fba50a91a1268603a9126c665a291949d1a74f98955eca676957b85edc9c87ac','fit_rescue_above','fit_rescue_around')
                        b.phase='fit_rescue_around'
                        b.stage='f1'
                        policy=next(v for _,k,v in old if k=='policy')
                        q.foot=np.array(policy['feedback']['rim_center'])
                        from goal_harness import rotation as rot
                        q.axis=rot(policy['feedback']['surface'])
                        q.length=48. if policy['index'] else 50.
                        from whole import BodyIK
                        io.body=BodyIK(m,False,'left')
                        io.body.left_goal=np.array(next(v['hands']['right']['xyz'] for t,k,v in old if k=='sensor' and t<cut and t>368515))*.001+[-.013,.31,-.061]
                    if late:
                        old,views,cut=advance_branch('t160-clear/06f-cross_frame-pin-61ffcfeb75-1797488870929792000.npz','b841e69791ba467e24ee55eec472a3ceabaa46a89a30f374cbd9e20005ceec23','fit_rescue_above','fit_rescue_around')
                        b.phase='fit_rescue_around'
                        b.stage='f1'
                        policy=next(v for _,k,v in old if k=='policy' and v['phase']=='fit_rescue_check')
                        q.foot=np.array(policy['feedback']['rim_center'])
                        from goal_harness import rotation as rot
                        q.axis=rot(policy['feedback']['surface'])
                        q.length=48. if policy['index'] else 50.
                        from whole import BodyIK
                        io.body=BodyIK(m,False,'left')
                        io.body.left_goal=np.array(next(v['hands']['right']['xyz'] for t,k,v in old if k=='sensor' and t<cut and t>373398))*.001+[-.013,.31,-.061]
                    if liftf:
                        old,views,cut=advance_branch('t162-tilt/06f-cross_frame-pin-861bd0c2ea-1797489093215149000.npz','8a4aa277e682ff4a9d6092edbe3e71c90240f9ea81fdaddd850aa819f757e288','fit_rescue_put','fit_rescue_outside')
                        b.phase='fit_rescue_outside'
                    if across:
                        old,views,cut=advance_branch('t163-tilt/06f-cross_frame-pin-612de85d67-1797489175360060000.npz','1ddfe5322b0779b2279f31410601ddd22a0986a9a47b608b236279182a2666f8','fit_rescue_put','fit_rescue_right')
                        b.phase='fit_rescue_right'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)

                    if deliver:
                        old,views,cut=advance_branch('t166-tilt/06f-cross_frame-pin-0cb13e6cfa-1797489331473561000.npz','1c85fa71fe9e3e07392bfcfd841723da7c4007e5cac18c8b87734415113e04e0','fit_rescue_reach','fit_rescue_cross')
                        b.phase='fit_rescue_cross'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)

                    if upright:
                        old,views,cut=advance_branch('t169-tilt/06f-cross_frame-pin-117dfcc475-1797489528662244000.npz','2d63b8d3902f3f8cb7fd12bfd59e926c87cde94d7b2b2482d304778943a66e6c','fit_rescue_hover','fit_rescue_reach')
                        b.phase='fit_rescue_reach'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        q.decision=next(v for _,k,v in old if k=='policy')['index']
                        s0=next(v for _,k,v in old if k=='policy')['system0']['completed']

                    if settlef:
                        old,views,cut=advance_branch('t172-tilt/06f-cross_frame-pin-1a12c0b95d-1797489761030933000.npz','86c5c6036541d910fa6aaa9800c7e9588274f65515a1739b3bf7b3373593763f','fit_rescue_stand','fit_rescue_shift')
                        b.phase='fit_rescue_shift'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        q.axis=rot(prior['rot'])
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if retake:
                        old,views,cut=advance_branch('t173-tilt/06f-cross_frame-pin-3cfd547347-1797489828777354000.npz','89b72a986881d863a5d8c9c70d3b1b02f94c89e403ae23efda80efbc4678ebfa','fit_rescue_scan2','fit_rescue_unload')
                        b.phase='fit_rescue_unload'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if casef:
                        old,views,cut=advance_branch('t175-tilt/06f-cross_frame-pin-d48b474cc8-1797490033110598000.npz','835b426b46cbcb1373cfff44c2f427bf39b8fd356f27b0d81bee62a43bd706ca','fit_rescue_caseabove','fit_rescue_casenear')
                        b.phase='fit_rescue_casenear'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        q.R=rot(prior['rot'])
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.component=np.array(next(v for t,k,v in old if k=='policy')['feedback']['base'])
                        q.pick=q.component+[-6.4,8.9,31.8]

                    if dropf:
                        old,views,cut=advance_branch('t177-tilt/06f-cross_frame-pin-4c8e260ebe-1797490172878048000.npz','29a885af487e208c82d23440a986bdc51cb39266e91c844c7d1249784f2e52d6','fit_rescue_casehover','fit_rescue_casepass')
                        b.phase='fit_rescue_casepass'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.pick[0]-=2.

                    if third:
                        old,views,cut=advance_branch('t185-tilt/06f-cross_frame-pin-d7700e00af-1797490682483878000.npz','c2d5044134eeb4b3cff344a87928fe6ebb4e5e01b7db58e95dd39067759309fb','fit_rescue_caseout','fit_rescue_casefree')
                        b.phase='fit_rescue_casefree'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.rest=rot(prior['rot'])
                        # Recover the last optical deck fit from the signed
                        # case-hover command and its wrist calibration.
                        hover=next(g['goal'] for t,g in views if g['phase']=='fit_rescue_casehover')
                        q.base=np.array(hover['xyz'])-[-24.96,36.39,68.]+rot(hover['rot'])@q.R.T@(q.component-q.pick+[.47,3.,1.5])

                    if cross3:
                        old,views,cut=advance_branch('t186-tilt/06f-cross_frame-pin-6189f1c624-1797490811594844000.npz','d50f299294c726bfa7969a40345ad7cc3e0746371d26add3a8d65448ccae92d4','fit_fast_in','fit_fast_out')
                        b.phase='fit_fast_out'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='seat0'
                        q.second=False
                        q.angle=prior['aux']['opposition'][0]
                        q.R=np.array(prior['rot'])
                        q.close=prior['grip']
                        io.body.left_goal=next(np.array(v['hands']['right']['xyz'])*.001 for t,k,v in reversed(old) if k=='sensor' and t<cut)

                    if hole3:
                        old,views,cut=advance_branch('t187-tilt/06f-cross_frame-pin-e3d6b89f91-1797490947026142000.npz','6428da05c812b7037fd7677318a125b4c36e3b31ab36bf8ba9721eb512864eb4','fit_fast_install','fit_fast_above')
                        b.phase='fit_fast_above'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        io.body.left_goal=np.array([.275,-.28,1.125])
                        io.body.stationary=True
                        q.wrist=prior['rot']
                        q.tcp=np.array(prior['xyz'])+[8,7,-12]

                    if fourth:
                        old,views,cut=advance_branch('t190-tilt/06f-cross_frame-pin-731b874c8f-1797491220892650000.npz','23fcdc8687d981090d18498d572713d0ec21d66bd34d984d357f34797271c9ff','fit_fast_check','fit_fast_open_tip')
                        b.phase='fit_fast_open_tip'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.wrist=prior['rot']

                    if hole4:
                        old,views,cut=advance_branch('t191-tilt/06f-cross_frame-pin-381ec12338-1797491316253401000.npz','e0bf8a47af1083eba06fbfafe07ec17b0f4e29dcc51d42d8892c575060fa0cc3','fit_fast_above','fit_fast_high')
                        b.phase='fit_fast_high'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.wrist=prior['rot']
                        q.close=prior['grip']
                        q.angle=prior['aux']['opposition'][0]
                        q.tcp=np.array(prior['xyz'])-[15,12,156]
                        b.stage='seat1'

                    if clear2:
                        old,views,cut=advance_branch('t191-tilt/06f-cross_frame-pin-381ec12338-1797491316253401000.npz','e0bf8a47af1083eba06fbfafe07ec17b0f4e29dcc51d42d8892c575060fa0cc3','fit_fast_gate','fit_fast_return')
                        b.phase='fit_fast_return'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='seat1'
                        q.verify_third=True
                        q.seen=[]
                        q.scan=0

                    if grip2:
                        old,views,cut=advance_branch('t197-tilt/06f-cross_frame-pin-72f883d58d-1797491919025218000.npz','1e9e9099e38c86559a40e9e6047e13df956d9a91b3a4117985b3c0962c6a8e3c','fit_fast_isolateover','fit_fast_isolatepass')
                        b.phase='fit_fast_isolatepass'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.third_confirmed=True
                        q.verify_third=False
                        q.motor=q.base+[28.,36.,-5.5]

                    if park2:
                        old,views,cut=advance_branch('t199-tilt/06f-cross_frame-pin-3ca369f874-1797492163761956000.npz','8ec8e3f565df29de7ef4dc65b3ccf7d43f31659999f044c8c1d253f7c7588e0d','fit_fast_isolaterest','fit_fast_isolateback')
                        b.phase='fit_fast_isolateback'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if tighten1:
                        old,views,cut=advance_branch('t200-tilt/06f-cross_frame-pin-54a18876d8-1797492446560657000.npz','a2b2796d18a8400d4e55ee8b3cd02b4655ea3177f2c0a4068327f108c6f20b68','fit_fast_check','fit_fast_open_tip')
                        b.phase='fit_fast_open_tip'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.wrist=prior['rot']
                        q.angle=prior['aux']['opposition'][0]
                        q.isolated=True
                        q.rack_key=np.array(next(v['feedback']['estimated_end'] for t,k,v in old if k=='policy' and v['phase']=='fit_fast_view'))-[34.,0.,0.]

                    if align1:
                        old,views,cut=advance_branch('t201-tilt/06f-cross_frame-pin-0fe04be9cb-1797492582645562000.npz','acc818eb32c723a1225b12697bd721bf0db29d458c087060bf83c06286d62622','fit_tool_f1_approach','fit_tool_f1_hover')
                        b.phase='fit_tool_f1_hover'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight0'
                        q.reverse=next(v['index'] for t,k,v in old if k=='policy')
                        q.grasp=np.median(next(v['feedback']['caps'] for t,k,v in old if k=='policy'),0)-[0,0,39.]

                    if torque1:
                        old,views,cut=advance_branch('t205-tilt/06f-cross_frame-pin-ab69211b8f-1797493041302712000.npz','3438d8a89938c22e3b199889f87ca8272746bebc66ddf03d8aaecf4a9ce72614','fit_tool_f1_hold_correct','fit_tool_f1_hold_brace')
                        b.phase='fit_tool_f1_hold_brace'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight0'

                    if rethread:
                        old,views,cut=advance_branch('t209-tilt/06f-cross_frame-pin-9f0a51f614-1797493322174018000.npz','fb8e39ed60ce3c83aa4f8a1d80b3e3cfeaf0c568816c9f8d050a0984985fa493','fit_tool_f1_hold_retreat','fit_tool_f1_hold_settle')
                        b.phase='fit_tool_f1_hold_settle'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight0'

                    if inner1:
                        old,views,cut=advance_branch('t212-tilt/06f-cross_frame-pin-fb90fb368a-1797493610682728000.npz','ca46e5888851cb97f7f4461d89e6617a071a9c8205497e5dd37c25efd37ab4a0','fit_tool_f1_hold_retreat','fit_tool_f1_hold_done')
                        b.phase='fit_tool_f1_hold_done'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight0'

                    if torque2:
                        old,views,cut=advance_branch('t217-tilt/06f-cross_frame-pin-048c20ea6a-1797494165169914000.npz','31cf4194c9248bbd8294ab66333d39df9c47eb475c06543a10c75e0e46447241','fit_tool_f1_hold_pre','fit_tool_f1_hold_move')
                        b.phase='fit_tool_f1_hold_move'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight1'

                    if adjust2:
                        old,views,cut=advance_branch('t219-tilt/06f-cross_frame-pin-84d0199bed-1797494411439436000.npz','45491215a4b32aa0a7a0adfa4e817f7e7a5613c0ade5d35e2b579ff83e3f477d','fit_tool_f1_hold_seek','fit_tool_f1_hold_left')
                        b.phase='fit_tool_f1_hold_left'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight1'
                        q.seek=next(v['index'] for t,k,v in old if k=='policy' and t==cut)

                    if plate2:
                        old,views,cut=advance_branch('t220-tilt/06f-cross_frame-pin-6d19eab160-1797494568720549000.npz','f60bb0a298f9bf92a49afbf20997055ff93bc10c981bbf3f527ebaaa030e4e7b','fit_fast_plate_rise','fit_fast_plate_test')
                        b.phase='fit_fast_plate_test'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='plate'
                        route=next(v for t,k,v in old if k=='policy' and v['phase']=='fit_fast_plate_inspect')
                        q.foot=np.median(route['feedback']['shoe_views'],0)
                        q.top=q.foot[2]+24.25+route['options'][route['index']]['lift']

                    if plumb2:
                        old,views,cut=advance_branch('t221-tilt/06f-cross_frame-pin-346dcb8ef5-1797494690919990000.npz','c5a79b48a16f0ab358c4147ec9aa3d0f9050527d6938697aceae5a913c185e31','fit_fast_plate_low','fit_fast_plate_down')
                        b.phase='fit_fast_plate_down'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if endplate:
                        old,views,cut=advance_branch('t222-tilt/06f-cross_frame-pin-44479ea063-1797494746808915000.npz','53ae3ce6b88032e499ef5162629be24d9ab54028d67c335e4e2276e4c8cd15f1','fit_fast_plate_away','fit_fast_plate_release')
                        b.phase='fit_fast_plate_release'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if endgrip:
                        old,views,cut=advance_branch('t224-tilt/06f-cross_frame-pin-73f768e100-1797494947588717000.npz','4e4efcdc441a643893b7520cc6e03367daa69a6b0f4f8ff124b522e83f054ea5','fit_fast_lower','fit_fast_over')
                        b.phase='fit_fast_over'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='seat2'
                        plan=next(v for t,k,v in old if k=='policy' and v['phase']=='fit_fast_view')
                        q.target=np.asarray(plan['feedback']['estimated_end'])-[34.*plan['index'],0,0]
                        q.rack_key=np.asarray(plan['feedback']['estimated_end'])-[34.*(1-plan['index']),0,0]
                        q.angle=prior['aux']['opposition'][0]
                        q.pre=[.042,.308,.087]
                        q.close=[.131,.308,.179]

                    if endcarry:
                        old,views,cut=advance_branch('t225-tilt/06f-cross_frame-pin-5073dc27d2-1797495078304109000.npz','314f594ef9f4ac3afed241499a3f0893a2fb5d52ce879f423aa9bbfc9458c333','fit_fast_turn','fit_fast_in')
                        b.phase='fit_fast_in'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.R=prior['rot']

                    if fixture:
                        old,views,cut=advance_branch('t226-tilt/06f-cross_frame-pin-773b51ea74-1797495191726161000.npz','907801d47e4e1237720e4bdc2894b95174634d7d91e74dafb8498e904c4cec4d','fit_fast_above','fit_fast_high')
                        b.phase='fit_fast_high'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.close=prior['grip']
                        from pad_fixture import record
                        dest=folder/args.destination
                        dest.mkdir(exist_ok=True)
                        fixture_event=record(m,io.d,dest/'pad_install.npz')
                        rec.events.append([io.steps,'program_install',fixture_event])
                        print('program_install',fixture_event)

                    if inside:
                        old,views,cut=advance_branch('p04-tilt/06f-cross_frame-pin-3a5e93247e-1797495546234331000.npz','4eeeb152c8dcefbe5994988c89b105888352f614520136939d1c06ce4fc2fcdd','fit_fast_high','fit_fast_turn')
                        b.phase='fit_fast_turn'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.close=prior['grip']
                        q.angle=prior['aux']['opposition'][0]
                        b.stage='seat3'

                    if regrip:
                        old,views,cut=advance_branch('p04-tilt/06f-cross_frame-pin-3a5e93247e-1797495546234331000.npz','4eeeb152c8dcefbe5994988c89b105888352f614520136939d1c06ce4fc2fcdd','fit_fast_shift','fit_fast_over')
                        b.phase='fit_fast_over'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='seat3'
                        q.target=np.array(prior['xyz'])+rot(prior['rot'])@[-18.6,.24,-22.5]-[.56,-.12,80.]
                        q.angle=prior['aux']['opposition'][0]
                        q.pre=prior['grip']
                        q.close=[.131,.308,.179]

                    if innerlast:
                        old,views,cut=advance_branch('p08-tilt/06f-cross_frame-pin-df159ce118-1797496016171029000.npz','6f8cc6541175c826f61ccf69faebec6403dc463e9aa3a8d143204438cebfe528','fit_fast_high','fit_fast_turn')
                        b.phase='fit_fast_turn'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.close=prior['grip']
                        b.stage='seat3'

                    if guidecap:
                        old,views,cut=advance_branch('p24-tilt/06f-cross_frame-pin-a3c2121a32-1797497114256697000.npz','1dddc869a4a60b56f6a787a6ad7853077dd573a2e16c958d871185888d0a111f','fit_fast_check','fit_fast_open_tip')
                        b.phase='fit_fast_open_tip'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.wrist=prior['rot']
                        q.angle=prior['aux']['opposition'][0]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]

                    if finalpair:
                        old,views,cut=advance_branch('p25-tilt/06f-cross_frame-pin-41eaeee4e2-1797497175434060000.npz','2caa107efa6e1a5d7a65e3d354f7918256a1809a38a1bbc864f657fd5d4ba420','fit_fast_check','fit_fast_back_thumb')
                        b.phase='fit_fast_back_thumb'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.wrist=prior['rot']
                        q.angle=prior['aux']['opposition'][0]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]

                    if lastbrace:
                        old,views,cut=advance_branch('p28-tilt/06f-cross_frame-pin-c09433f2a8-1797497349605265000.npz','54520371d8c56e6e14dc612c23576420a3656b1245c587cb2ae7630b93a45301','fit_tool_f1_hold_final_brace','fit_tool_f1_hold_final_stage')
                        b.phase='fit_tool_f1_hold_final_stage'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]
                        b.stage='tight1'
                        q.final_plate=q.inner=True
                        q.axis=np.array([.183,.048,0.])
                        q.grasp=np.array(next(g['goal']['xyz'] for t,g in views if g['phase']=='fit_tool_f1_down'))

                    if lastout:
                        old,views,cut=advance_branch('p30-tilt/06f-cross_frame-pin-5857a6fcfa-1797497667952258000.npz','700580557ba084f78b24eea110e547632f085333acf202ba602d095774a52bca','fit_tool_f1_hold_final_retreat','fit_tool_f1_hold_final_settle')
                        b.phase='fit_tool_f1_hold_final_settle'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        b.stage='tight1'
                        q.final_plate=True
                        q.axis=np.array([.183,.048,0.])
                        q.inner=True
                        q.goal=q.flange+rot([0,0,q.palm_yaw])@[47.5,50.,0.]

                    if restack:
                        old,views,cut=advance_branch('p31-tilt/06f-cross_frame-pin-4d27909c83-1797497825973524000.npz','ad81415e8705aff994d75930ce3ba4254a9550bdaaa7583f02c4e94426cfb427','fit_fast_plate_out','fit_tool_f1_hold_rest')
                        b.phase='fit_tool_f1_hold_rest'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]
                        q.final_plate=True

                    if seatu:
                        old,views,cut=advance_branch('p33-tilt/06f-cross_frame-pin-74d5da6064-1797498015922752000.npz','107330e994b89db0a7ae4ea3283ca9c99ada6c1ee195f7736b3ad776bf49c148','fit_fast_isolate_finish_across','fit_fast_isolate_finish_rise')
                        b.phase='fit_fast_isolate_finish_rise'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]
                        q.gap=next(v['options'][v['index']]['clearance'] for t,k,v in old if k=='policy' and t<=cut)

                    if loadtrial:
                        old,views,cut=advance_branch('p34-tilt/06f-cross_frame-pin-5d8314c6cf-1797498101362970000.npz','beb971f153e9e967c591c64fa403c60538059eeab489ba96bf1d062e0a94542c','fit_fast_isolate_finish_view','fit_fast_isolate_finish_open')
                        b.phase='fit_fast_isolate_finish_open'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]

                    if boxload:
                        old,views,cut=advance_branch('p35-tilt/06f-cross_frame-pin-ab95e241c0-1797498243660989000.npz','79cdd6d2de901e4487521f883c395437908b0fd4728a81b73b08f0c458446519','fit_fast_payload_edge','fit_fast_payload_over')
                        b.phase='fit_fast_payload_over'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        q.weight=[np.array(v['points']['weight']) for t,k,v in old if k=='sensor' and t<=cut and 'weight' in v['points'] and abs(v['points']['weight'][2]-800)<8]
                        q.raise_mm=16.
                        from whole import BodyIK
                        io.body=BodyIK(m,False,'right')
                        io.body.left_goal=np.array(next(v['hands']['left']['xyz'] for t,k,v in reversed(old) if k=='sensor' and t<=cut))*.001

                    if pushrear:
                        old,views,cut=advance_branch('p35-tilt/06f-cross_frame-pin-ab95e241c0-1797498243660989000.npz','79cdd6d2de901e4487521f883c395437908b0fd4728a81b73b08f0c458446519','fit_fast_payload_scan','fit_fast_payload_clear')
                        b.phase='fit_fast_payload_clear'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]
                        q.weight=[np.array(v['points']['weight']) for t,k,v in old if k=='sensor' and t<=cut and 'weight' in v['points'] and abs(v['points']['weight'][2]-800)<8]
                        from whole import BodyIK
                        io.body=BodyIK(m,False,'left')
                        io.body.left_goal=np.array(next(v['hands']['right']['xyz'] for t,k,v in reversed(old) if k=='sensor' and t<=cut))*.001

                    if freeleft:
                        old,views,cut=advance_branch('p41-tilt/06f-cross_frame-pin-3e6729959b-1797498839265880000.npz','c02ec4e5d4d3fa562f0eec185d9dcd2f832d90d0f2c04baab4fc3846a6331fde','fit_fast_payload_scan','fit_fast_payload_clearance')
                        b.phase='fit_fast_payload_clearance'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]

                    if receiveblock:
                        old,views,cut=advance_branch('p42-tilt/06f-cross_frame-pin-07a462b96a-1797498967854368000.npz','97fda512cbcb5492ecf717adfaca9ca6c04d95967fbb70f296d87fc7a5552744','fit_fast_payload_lower','fit_fast_payload_carry')
                        b.phase='fit_fast_payload_carry'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]
                        view=np.array(next(v['points']['fixture_rim'] for t,k,v in reversed(old) if k=='sensor' and t<=cut and 'fixture_rim' in v['points']))
                        q.flange=view[:3]
                        q.palm_yaw=view[3]
                        from whole import BodyIK
                        io.body=BodyIK(m,False,'right')
                        io.body.left_goal=np.array(next(v['hands']['left']['xyz'] for t,k,v in reversed(old) if k=='sensor' and t<=cut))*.001

                    if handhold:
                        old,views,cut=advance_branch('p44-tilt/06f-cross_frame-pin-0e06bc7863-1797499153902112000.npz','502d89ac5d6340397f1d4805c6214cd4161993748bcc20f22cfb875fb0dc42f2','fit_fast_payload_withdraw','fit_fast_payload_open')
                        b.phase='fit_fast_payload_open'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

                    if unlock:
                        old,views,cut=advance_branch('p59-tilt/06f-cross_frame-pin-7433f4ebee-1797500155380600000.npz','edf3418842c6d3b93d94fb6e42e3480b01d92b3b8b40cb61bf65e6bbe22bf512','fit_fast_payload_release','fit_fast_payload_withdraw')
                        b.phase='fit_fast_payload_withdraw'
                        prior=next(g['goal'] for t,g in reversed(views) if t<cut)
                        s0=[v['history'] for t,k,v in old if k=='system0_result' and t<=cut][-3:]

            rec.events.append([io.steps,'prefix',str(file.name)])
        if case=='original':
            rec.rows=trace[start:end]
            io.steps=end
        else:
            session=Session(io,rec,b,limit_ms=io.steps+(40000 if flank else 65000 if other else 16200 if turn else 48000 if land else 55000 if bolts else 11300 if tower else 16900 if digits else 14100 if palm else 18300 if foot else 17300 if dock else 12200 if hang else 16100 if pivot else 11500 if orient else 13700 if patch else 13700 if finish else 26000 if carry else 12800 if ledge else 27800 if pin else 21800 if case=='guide' else 47500 if case=='yoke' else 45500))
            if upright:session.history.results.extend(s0)
            session.last='achieved'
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
            except Exception as exc:
                import traceback
                traceback.print_exc()
                rec.note(io.steps,'end',reason='exception',detail=repr(exc))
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
        if case=='guide' or (case in ('receive','assemble','yoke') and 'pin' not in b.evidence):
            # Keep controls without assigning a partial score. Full
            # accumulated trajectory is replayed when retrieval is plausible.
            a=np.array([])
            summary={"diagnostic":True,"deferred":True}
        else:
            summary,a=score(m,scoring_start,rec.rows)
        summary.update(control_times=dict(session.times) if case!='original' else {},tag=tag,case=case,source=source,build=hashlib.sha256((ROOT/'SHA256SUMS').read_bytes()).hexdigest(),start=start,end=io.steps,wall=wall,actions=rec.events)
        print(json.dumps({k:v for k,v in summary.items() if k!='actions'}))
        out=folder/args.destination
        out.mkdir(exist_ok=True)
        name=out/(tag+'-'+phase+'-'+('pin' if pin else case)+'-'+summary['build'][:10]+'-'+str(time.time_ns())+'.npz')
        np.savez(name,summary=json.dumps(summary,default=lambda a:a.tolist()),stats=a,rows=rec.rows)

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('tags',nargs='+')
    parser.add_argument('--phase',default='cross_frame')
    parser.add_argument('--cases',default='fixed,mobile')
    parser.add_argument('--lane',default='',choices=('clear','tilt','sweep'))
    parser.add_argument('--destination',default='.')
    args=parser.parse_args()
    folder=ROOT/'evidence'
    folder.mkdir(exist_ok=True)
    m=load()
    for tag in args.tags:run(m,tag,args.phase,args.cases.split(','),folder)
