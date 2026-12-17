"""Offline only. Verify a newly sealed Home run and replay both physical histories."""
import copy
import json
from dataclasses import asdict
from pathlib import Path
import sys
import tempfile
import numpy as np

from core import js, publish
from brain import GRAPH
from offline import verify,judge,Exam,FINGERS
from score_no_pin import Measurements,digest,load,mj,stamp,ROOT
from pad_service import install,active
from provenance import Journal,fingerprint


def audit_events(folder,proto):
    source = proto.copy()
    header = source.pop('provenance')
    journal = Journal(fingerprint(source),header['run'])
    if journal.header!=header:
        raise ValueError('incorrect source')
    with (folder/'events.jsonl').open() as f:
        latest = None
        installed = None
        previous = None
        for event in map(json.loads,f):
            k,t = event['event'],event['ms']
            if k=='observe':
                row = event['provenance']
                o = event['observation']
                if (row['ms']!=t or event['image']!=t or row['frame']!=o['digest']
                        or row['packet']['sensor']!=fingerprint(o)):
                    raise ValueError('sensor substitution')
                check = journal.record(t,o['digest'],row['phase'],row['outcome'],row['packet'],row['marks'])
                if check!=row or asdict(journal.tip)!=event['tip']:
                    raise ValueError('changed event chain')
                journal.check(event['evidence'])
                previous,latest = latest,event
            if k=='program_install':
                if (installed or t!=journal.tip.ms or event['parent']!=journal.tip.head
                        or event['run']!=header['run'] or latest['provenance']['phase']!='fit_stack_grasp_back'):
                    raise ValueError('program installation mismatch')
                installed = event
            if k=='checkpoint' and (t!=journal.tip.ms or event['tip']!=asdict(journal.tip)):
                raise ValueError('checkpoint mismatch')
            if k=='request' and event['kind']=='submit' and event['result']=='accepted':
                if (not installed or not previous or journal.tip.ms!=t or set(journal.ids)!=set(GRAPH)
                        or event['source']!='policy' or event['evidence']!=sorted(GRAPH)
                        or t-previous['ms']<300 or latest['provenance']['phase']!='verify_complete'
                        or latest['observation']['head_digest']==previous['observation']['head_digest']):
                    raise ValueError('unconfirmed submission')
                pad = latest['evidence']['pad']['observation']
                if pad['kind']!='program_install' or pad['installed_ms']!=installed['ms'] or pad['run']!=header['run']:
                    raise ValueError('pad evidence mismatch')
    if installed:
        seal = json.loads((folder/'seal.json').read_text())
        for name in ('program_pad/event.json','program_pad/states.npz'):
            if digest(folder/name)!=seal[name]:
                raise ValueError('pad record mismatch')
    return journal.tip,installed


def score(folder):
    proto,ev = verify(folder)
    tip,service = audit_events(folder,proto)
    m = load()
    assert stamp(m)==proto['model'] and proto['mode']=='fusion25' and proto['seed']==5
    n = ev[-2]['ms']
    if not n:
        raise ValueError('empty run')
    assert (folder/'states.bin').stat().st_size==n*8*(m.nq+m.nu)
    rows = np.memmap(folder/'states.bin','<f8','r',shape=(n,m.nq+m.nu))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key('home').id)
    mj.mj_forward(m,d)
    jm = copy.copy(m)
    jd = mj.MjData(jm)
    mj.mj_copyData(jd,jm,d)
    stock,measured = [],[]
    official = Exam(jm,stock.append)
    physical = Measurements(m,measured.append)
    for i,b in enumerate(m.geom_bodyid):
        name = m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):
            official.names[i]=physical.names[i]=name
    results = folder.parent/(folder.name+'_audit')
    results.mkdir()
    def trace(name):
        return np.lib.format.open_memmap(results/name,mode='w+',dtype='float64',shape=((n+9)//10,7+m.nq))
    strict,observed = trace('official.npy'),trace('physical.npy')
    intervention = first = None
    expected = m.eq_active0.copy()
    for t,row in enumerate(rows):
        if service and t==service['ms']:
            intervention = install(m,d,folder/'program_pad',t,service['parent'])
            expected = active(m)
            assert 'link' in physical.done and not physical.done.intersection({'pad','bent','touch_test','module_test'})
            # Enable only the stock detector's prerequisites on this independent
            # track after exact service replay. This creates no manual pad receipt.
            physical.done.add('pad')
        d.ctrl[:]=jd.ctrl[:]=row[m.nq:]
        official.update(jd)
        physical.update(d)
        mj.mj_step(jm,jd)
        mj.mj_step(m,d)
        assert np.array_equal(d.qpos,row[:m.nq]) and np.array_equal(d.eq_active,expected),t
        if first is None and not np.array_equal(jd.qpos,d.qpos):
            first=t+1
        if (t+1)%10==0 or t+1==n:
            for file,data in ((strict,jd),(observed,d)):
                file[t//10,0]=data.time
                file[t//10,7:]=data.qpos
        if (t+1)%20000==0:
            print(t+1,'ms',sorted(physical.done-{'pad'}))
    for array in (strict,observed):
        array.flush()
    assert bool(intervention)==bool(service)
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        run = work/'runs/n1'
        run.mkdir(parents=True)
        (work/'reviews').symlink_to(Path('n1/reviews').resolve())
        publish(run/'freeze.json',proto)
        decisions = [x for x in ev if x['event']=='decision']
        ends = {x['seq']:x['ms'] for x in ev if x['event']=='return'}
        for x in decisions:
            frame = run/f"frame_{x['seq']:06d}"
            frame.mkdir()
            np.savez(frame/'transition.npz',action=js(x['goal']),ctrl=rows[x['ms']:ends[x['seq']],m.nq:])
        publish(run/'events.json',decisions+[dict(event='end',t=n/1000,frozen=True)])
        def audit(receipts,path):
            (run/'fastening.jsonl').write_text(''.join(js(e)+'\n' for e in receipts))
            trace_path = run/'trace.npy'
            trace_path.unlink(missing_ok=True)
            trace_path.symlink_to(path)
            before = judge.CASE
            try:
                judge.CASE=work
                return judge.audit('n1',write=False)
            finally:
                judge.CASE=before
        original = audit(stock,results/'official.npy')
        amended = audit(measured,results/'physical.npy')
        del amended['checks']['pin'],amended['checks']['pad']
        amended['checks']['program_install']=bool(intervention)
        amended['passed']=all(amended['checks'].values())
    from open_station import applicability
    result = dict(fixed_open=applicability(load(),amended),seal=digest(folder/'seal.json'),ms=n,tip=asdict(tip),termination=ev[-2]['reason'],
                  requests=[x for x in ev if x['event']=='request'],first_divergence_ms=first,
                  original=original,original_marks=stock,program=amended,program_measured=measured,
                  program_install=intervention,sha256={p.name:digest(p) for p in results.glob('*.npy')})
    publish(results/'score.json',result)
    print(js(result))


if __name__=='__main__':
    label = sys.argv[1]
    if not label.isidentifier() or not __debug__:
        raise ValueError('label or disabled assertions')
    volume = Path((ROOT/'EXTERNAL_ROOT').read_text().strip()).resolve(strict=True)
    if volume.parent!=Path('/mnt/manufactory') or not volume.name.startswith('n1_no_pin_program.'):
        raise ValueError('dedicated external directory required')
    score(volume/'evidence'/label)
