"""Diagnostic on a single sealed final RGB-D frame. No stepping, actions or claims."""
import json
import sys
import numpy as np
from brain import Brain,MOUNTS
from candidate_report import LAST
from chain import ARCH,source,digest
from core import js,publish
from final_vision import current_view
from live import Camera,load
from test_search import read_hands,render


def inspect():
    p = source('rload39')
    assert digest(p)==LAST
    data = np.load(p)
    meta = json.loads(str(data['summary']))
    saved = next(s for t,k,s in meta['actions'] if t==meta['end'] and k=='sensor')
    m = load()
    camera = Camera(m)
    camera.inspect_mounts = True
    camera.start()
    try:
        obs = render(camera,meta['end'],data['rows'][-1,:m.nq],read_hands(dict(observation=saved)))
        assert obs.digest==saved['digest']
        view = current_view(obs)
        return dict(source=LAST,ms=obs.ms,single_frame=True,digest=obs.digest,head_digest=obs.head_digest,
                    observed={k:view.points.get(k) for k in ('base',*MOUNTS,'weight')},
                    assembled_visible=Brain().assembled(view))
    finally:
        camera.inbox.offer(None)
        camera.join()


if __name__=='__main__':
    name = sys.argv[1]
    assert name.isidentifier()
    out = ARCH/name/'optical.json'
    assert out.parent.is_dir() and not out.exists()
    record = inspect()
    publish(out,record)
    print(js(record))
