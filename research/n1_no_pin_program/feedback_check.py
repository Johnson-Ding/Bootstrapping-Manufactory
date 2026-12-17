"""Validate timestamps, sensor lineage, request summaries and resulting actions."""
from chain import ARCH,history,digest,source
from collections import deque
import hashlib,json,sys
import numpy as np

def inspect(label):
    files=history(label)
    recent=deque(maxlen=12)
    traces=[]
    for path in files:
        meta=json.loads(str(np.load(path)['summary']))
        if 'input_stream' not in meta:continue
        assert meta['input_stream']==list(recent)
        actions=meta['actions']
        ticks=[]
        # The continuation restores at the first return at the terminal
        # timestamp. Check later zero-duration IK previews too, then discard
        # their samples when comparing the next segment's input stream.
        terminal=next(i for i,(t,k,v) in enumerate(actions) if t==meta['end'] and k=='return')
        for i,(t,key,v) in enumerate(actions):
            if i==terminal:restored=recent.copy()
            if i>terminal:
                assert t==meta['end']
                if key=='return':assert v['elapsed']==0
            if key=='system0':
                row=v['sample']
                assert row['ms']==t
                assert row.get('control_ms',t)<=t
                np.testing.assert_allclose(np.subtract(row['goal_mm'],row['actual_mm']),row['error_mm'],atol=.000002)
                if row['result']=='running':ticks.append(t)
                recent.append(row)
            if key!='policy' or 'system0' not in v:continue
            data=v['system0']
            assert data['as_of_ms']==v['image']<=t
            assert hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()==v['system0_sha']
            if 'rechecked' not in v:assert data['series']==list(recent)
            assert all(r['ms']<=v['image'] for r in data['series'])
            step=next(a for ms,k,a in actions[i+1:] if k=='decision' and a['seq']==v['next_seq'])
            done=next((ms,a['reason']) for ms,k,a in actions[i+1:] if k=='return' and a['seq']==step['seq'])
            traces.append(dict(label=path.parent.name,segment_sha=digest(path),request_ms=t,model=v['requested_model'],
                source=v['source'],packet_sha=v['packet_sha'],system0_sha=v['system0_sha'],series=data['series'],
                index=v['index'],choice=v['options'][v['index']],seq=step['seq'],phase=step['phase'],goal=step['goal'],result=done))
        recent=restored
        assert ticks==list(range((meta['start']//200+1)*200,meta['end']+1,200)),(path,ticks)
    return traces
if __name__=='__main__':
    traces=[]
    for label in sys.argv[1:]:traces+=inspect(label)
    for item in traces:
        series=item['series']
        print(item['label'],item['source'],len(series),series[-1]['result'],series[-1]['load_N'],item['index'],item['seq'],item['phase'],item['result'])
    (ARCH/'feedback.json').write_text(json.dumps(traces,indent=2))
