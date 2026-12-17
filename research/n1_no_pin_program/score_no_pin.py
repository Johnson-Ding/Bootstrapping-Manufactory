"""Standalone sealed-episode audit. No callbacks to the controller."""
import copy,hashlib,itertools,json,sys,tempfile
from pathlib import Path
import numpy as np
from offline import Exam,FINGERS,verify,judge,js
from nail_model import load,mj,stamp
from experiments.bh03_open_exam import fits,pose,SITES

ROOT=Path(__file__).resolve().parent
def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
class Measurements(Exam):
    def lock(self,d,k):
        # Only the independent exam may activate its own constraints. This scorer
        # observes the controls' unaltered dynamics and emits receipts only.
        self.emit(d,k,measured_only=True)

    def update(self,d):
        super().update(d)
        if 'link' not in self.done and {'drive','removed'}<=self.done and fits(d,'product_f2','printed_link',[0,0,0],.8,2):
            self.emit(d,'link',measured_only=True)

def assess(label):
    from chain import history,source
    import pad_service as service
    path=source('u09')
    segments=history(label)
    data=np.load(path)
    meta=json.loads(str(data['summary']))
    src=path.parent/'src'
    assert digest(src/'SHA256SUMS')==meta['build']
    for line in (src/'SHA256SUMS').read_text().splitlines():
        sha,n=line.split(maxsplit=1)
        assert digest((ROOT if n.startswith('../') else src)/n)==sha
    pair=ROOT.parent/'n1_paircheck/runs_v323/pair06/fusion25'
    assert digest(pair/'seal.json')==meta['source']
    proto,_=verify(pair)
    m=load()
    assert stamp(m)==proto['model'] and proto['seed']==5
    raw=np.memmap(pair/'states.bin','<f8','r',shape=(meta['start'],m.nq+m.nu))
    chain=[raw]
    for kind,sha in [('verified_prefix','cdf2f46c90754f729ab7f0243f21acf9f70c38bba5ba07f2150d93c975f3b8e7'),('verified_continuation','78397298805d4355a2ae2cef34cec85dd1f196eab6ce47af189aedb0d9452336')]:
        e=next(v for t,k,v in meta['actions'] if k==kind)
        file=ROOT/'evidence'/e['path']
        assert digest(file)==sha
        chain.append(np.load(file)['rows'][:e['ms']])
    assert sum(map(len,chain))==meta['action_start']==99193
    tail=data['rows']
    chain.append(tail)
    assert sum(map(len,chain))==meta['end']
    # Keep each sub-run's recorded controls. Discard only abandoned
    # zero-step terminal previews at a development branch point.
    controls=[tail[:,m.nq:].copy()]
    for path in segments:
        extra=np.load(path)
        section=json.loads(str(extra['summary']))
        assert section['start']==meta['end']
        rows=extra['rows']
        assert section['end']-section['start']==len(rows)
        meta['actions']=[v for v in meta['actions'] if v[0]<meta['end']]+section['actions']
        meta.update(end=section['end'],build=section['build'])
        controls.append(rows[:,m.nq:].copy())
    commands=np.concatenate(controls)
    del controls
    assert len(commands)==meta['end']-99193
    def recorded():
        yield from itertools.chain.from_iterable(chain)
        for f in segments:
            with np.load(f) as segment:
                yield from segment['rows']
    actual=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,actual,m.key('home').id)
    mj.mj_forward(m,actual)
    jm=copy.copy(m)
    jd=mj.MjData(jm)
    mj.mj_copyData(jd,jm,actual)
    marks=[]
    events=[]
    original=Exam(jm,marks.append)
    physical=Measurements(m,events.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):original.names[j]=physical.names[j]=name
    first=None
    # Persist the independently reproduced traces on the isolated scratch
    # volume so diagnostics never need the actor or a second physical run.
    audit_dir=path.parent
    def trace_file(name):
        return np.lib.format.open_memmap(audit_dir/name,mode='w+',dtype='float64',shape=((meta['end']+9)//10,7+m.nq))
    trace=trace_file('program_trace.npy')
    original_trace=trace_file('official_trace.npy')
    seated={}
    prior=[]
    install=None
    expected=m.eq_active0
    for i,row in enumerate(recorded(),1):
        if i==service.AT+1:
            assert digest(source('x04'))==service.PARENT
            assert any(x.parent.name=='x04' for x in segments)
            install=service.attach(m,actual)
            expected=service.active(m)
            # Keep the actual pre-service hand contact as history, require fresh
            # contact and flex from the original detector after installation.
            assert 'pad' in physical.done
            refresh={'bent','touch_test','module_test'}
            physical.done.difference_update(refresh)
            prior=[e for e in events if e['joint'].removeprefix('fasten_') in refresh|{'pad'}]
            events[:]=[e for e in events if e not in prior]
        actual.ctrl[:]=jd.ctrl[:]=row[m.nq:]
        original.update(jd)
        physical.update(actual)
        mj.mj_step(jm,jd)
        mj.mj_step(m,actual)
        assert np.array_equal(actual.qpos,row[:m.nq]),i
        assert np.array_equal(actual.eq_active,expected)
        if first is None and not np.array_equal(jd.qpos,actual.qpos):first=i
        if i%10==0 or i==meta['end']:
            ix=(i-1)//10
            original_trace[ix,0]=jd.time
            original_trace[ix,7:]=jd.qpos
            trace[ix,0]=actual.time
            trace[ix,7:]=actual.qpos
        if i>=99193:
            for k,(p,off) in SITES.items():
                if fits(actual,p,k,off,1,2):
                    item=seated.setdefault(k,dict(first=i,count=0))
                    item.update(last=i,count=item['count']+1)
        if i%10000==0:print(i,original.done,physical.done,flush=True)
    for v in (trace,original_trace):v.flush()
    (audit_dir/'detectors.json').write_text(js(dict(strict=marks,measured=events,manual_history=prior)))
    for k in seated:
        p,off=SITES[k]
        x,R=pose(actual,p,k)
        seated[k]['end_mm_deg']=[np.linalg.norm(1000*x-off),np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1)))]
    with tempfile.TemporaryDirectory() as tmp:
        work=Path(tmp)
        run=work/'runs/n1'
        run.mkdir(parents=True)
        (work/'reviews').symlink_to(Path('n1/reviews').resolve())
        (run/'freeze.json').write_text(js(proto))
        dec=[(t,v) for t,k,v in meta['actions'] if k=='decision']
        records=[]
        for j,(t,v) in enumerate(dec):
            last=dec[j+1][0] if j+1<len(dec) else meta['end']
            frame=run/f'frame_{j:06d}'
            frame.mkdir()
            np.savez(frame/'transition.npz',action=js(v['goal']),ctrl=commands[t-99193:last-99193])
            records.append(dict(event='decision',ms=t,**v))
        records.append(dict(event='end',frozen=True,t=meta['end']/1000))
        (run/'events.json').write_text(js(records))
        def result(items,samples):
            np.save(run/'trace.npy',samples)
            (run/'fastening.jsonl').write_text(''.join(js(e)+'\n' for e in items))
            judge.CASE=work
            return judge.audit('n1',write=False)
        strict=result(marks,original_trace)
        side=result(events,trace)
        del side['checks']['pin']
        if install:
            del side['checks']['pad']
            side['checks']['program_install']=install['constraint']=='fasten_pad'
        side['passed']=all(side['checks'].values())
    rejected=[g['phase'] for t,g in dec if t==meta['end']]
    assert not any('pin' in g['phase'] and g['phase']!='fit_stack_pinch' for t,g in dec)
    actual_bolts={int(k):dict(turn_rad=float(actual.joint(f'turn_{k}').qpos[0]),feed_mm=float(actual.joint(f'feed_{k}').qpos[0]*1000),credit=float(physical.credit[k]),paired_s=float(physical.seconds[k])) for k in physical.bolts}
    result=dict(examiner=digest(Path(__file__)),terminal_previews=rejected,physical_bolts=actual_bolts,sha=digest(path),build=meta['build'],ms=meta['end'],replayed_from_home=True,official_exam_first_divergence_ms=first,original=strict,original_marks=marks,no_pin=side,no_pin_measured=events,placement_only=seated)
    assert i==meta['end']
    result['continuations']=[dict(label=x.parent.name,sha=digest(x)) for x in segments]
    if install:
        result['manual_history']=prior
        result['program_install']=install
        result['program']=result.pop('no_pin')
        result['program_measured']=result.pop('no_pin_measured')
    result['trace_sha256']={k:digest(audit_dir/k) for k in ['program_trace.npy','official_trace.npy','detectors.json']}
    target=path.parent/('program_score.json' if install else 'score.json')
    if not segments and target.exists():
        print('retained frozen u09 receipt')
    else:
        tmp=target.with_suffix('.tmp')
        tmp.write_text(json.dumps(result,indent=2,default=lambda x:x.tolist()))
        tmp.replace(target)
    print(js(result))
if __name__=='__main__':assess(sys.argv[1])
