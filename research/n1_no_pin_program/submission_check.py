"""Replay the two recorded camera observations through the unchanged authorization gate."""
from pathlib import Path
from types import SimpleNamespace
import json,sys
import numpy as np
from chain import source,digest
from brain import Brain,GRAPH
from assembly33 import Fit
from post import Post
from palm import Palm
from fastener import Fastener
from runtime import Session

def check(label):
    src=source(label)
    a=json.loads(str(np.load(src)['summary']))
    t=a['end']
    frames=[g for ms,k,g in a['actions'] if ms==t and k=='sensor']
    last=next(g for ms,k,g in reversed(a['actions']) if k=='decision' and ms<t)
    b=Brain(5)
    b.fit=Fit()
    b.fit.post=Post(None,[])
    b.fit.post.palm=Palm(np.array(a['base']))
    b.fit.post.palm.fast=Fastener(b.fit.post.palm.base)
    b.phase=last['phase']
    b.stage=last['stage']
    # The development recorder stored observations and end reasons, but
    # omitted the request log. Reconstruct it without making any new moves.
    requests=[]
    def log(event,**kw):requests.append(kw)
    session=SimpleNamespace(brain=b,io=SimpleNamespace(steps=t),move=None,log=log,
        stop=lambda reason,detail:requests[-1].update(end=reason,detail=detail))
    details=[]
    for frame in frames:
        o=SimpleNamespace(ms=t,search=SimpleNamespace(motors=(),shoes=(),**frame['search']),points={k:np.asarray(v) for k,v in frame['points'].items()},
            hands={s:SimpleNamespace(**{k:np.asarray(v) for k,v in h.items()}) for s,h in frame['hands'].items()})
        phase=b.phase
        req=b.decide(o,'achieved')
        details.append(dict(ms=t,digest=frame['digest'],phase=phase,assembly_visible=b.assembled(o),
            points={n:frame['points'].get(n) for n in ('base','weight','f1','f2','thumb')},
            confirm=b.confirm,final_ok=b.final_ok,missing=sorted(set(GRAPH)-set(b.evidence))))
        Session.request(session,req,'policy')
    assert [r['result'] for r in requests]==['rejected','accepted']
    assert [r['kind'] for r in requests]==['submit','blocked']
    end=next(g for ms,k,g in a['actions'] if k=='end')
    assert (end['reason'],end['detail'])==(requests[-1]['end'],requests[-1]['detail'])
    result=dict(source=digest(src),reconstructed=True,observations=details,requests=requests)
    print(requests)
    (src.parent/'submission.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':check(sys.argv[1])
