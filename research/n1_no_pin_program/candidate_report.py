"""Summarize the first sealed development candidate without writing to its archive."""
import json
from pathlib import Path
import sys
import numpy as np
from chain import ARCH,digest,source,history
from core import publish

LAST = '3f736c292687d569f761d61a4f7d0ad5b97d28db0825d6d887442abb9c73233e'


def longest(rows, mask):
    cuts = np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int)))
    if not len(cuts):
        return None
    a,b = max(cuts.reshape(-1,2),key=lambda x:x[1]-x[0])
    q = rows[a:b]
    return dict(first_ms=int(q[0,0]),last_ms=int(q[-1,0]),duration_ms=len(q),
                min_height_mm=float(min(q[:,1])),max_height_mm=float(max(q[:,1])),
                min_opposing_N=q[:,2:5].min(0).tolist(),max_opposing_N=q[:,2:5].max(0).tolist(),
                min_other_N=float(min(q[:,5])),max_other_N=float(max(q[:,5])),
                max_hand_N=q[:,6:8].max(0).tolist())


def compare():
    root = ARCH/'rload39'
    s = json.loads((root/'program_score.json').read_text())
    assert s['sha']==LAST==digest(source('rload39'))
    assert s['examiner']==digest(root/'auditor.py') and s['replayed_from_home']
    files = history('rload39')
    assert s['continuations']==[dict(label=f.parent.name,sha=digest(f)) for f in files]
    for name,sha in s['trace_sha256'].items():
        assert digest(root/name)==sha
    def rows(labels):
        pieces = []
        for label in labels:
            p = source(label)
            assert p in files
            meta = json.loads((p.parent/'windows.json').read_text())
            assert meta['segment']==digest(p)
            x = np.load(p.parent/'windows.npy')
            np.testing.assert_array_equal(x[:,0],np.arange(*meta['ms']))
            pieces.append(x)
        r = np.concatenate(pieces)
        assert np.all(np.diff(r[:,0])==1)
        return r
    rest = rows(['q39'])
    carrying = rows(['rload35','rload36','rload37'])
    released = rows(['rload39'])
    result = dict(first_candidate=LAST,score_sha=digest(root/'program_score.json'),
                  end_ms=s['ms'],segments_after_u09=len(files),first_divergence_ms=s['official_exam_first_divergence_ms'],
                  placement=json.loads((ARCH/'seat.json').read_text()),program_install_ms=s['program_install']['ms'],
                  rest_before_stow=longest(rest,(rest[:,8]>0)&(rest[:,6:8].max(1)<=.25)),
                  three_contacts=longest(carrying,(carrying[:,8]>0)&(carrying[:,2:5].min(1)>.1)&
                                         (carrying[:,1]>823)&(carrying[:,5]==0)),
                  released=longest(released,released[:,9]>0),
                  physical_bolts=s['physical_bolts'],original=s['original'],program=s['program'])
    submission = json.loads((root/'submission.json').read_text())
    assert submission['source']==LAST
    result['submission'] = submission
    for key in ('original','program'):
        result[key+'_missing']=[name for name,ok in s[key]['checks'].items() if not ok]
    result['times_ms']={v['joint']:round(v['time']*1000) for v in s['program_measured']}
    from open_station import applicability
    from nail_model import load
    result['fixed_open'] = applicability(load(),s['program'])
    return result


if __name__=='__main__':
    label=sys.argv[1]
    if not label.isidentifier() or not __debug__:
        raise ValueError('new output label required')
    out=ARCH/label/'candidate.json'
    assert out.parent.is_dir() and not out.exists()
    report=compare()
    publish(out,report)
    print(json.dumps({k:report[k] for k in ('first_candidate','original_missing','program_missing','times_ms',
                                           'rest_before_stow','three_contacts','released')},indent=2))
