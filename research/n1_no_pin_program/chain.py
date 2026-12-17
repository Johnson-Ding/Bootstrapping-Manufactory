"""Read-only segment verification. Nested npz files are recorded only after completion."""
from pathlib import Path
import hashlib,json,sys
import numpy as np
from nail_model import load,mj
ROOT=Path(__file__).resolve().parent
ARCH=ROOT/'evidence'
SEALED='aa4b3e8dc7c4d7cebc8efa0eab4dfc4978d9b15083f13d6d56ccbcb31f4f25df'
def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def source(label):
    assert label.isidentifier()
    return next((ARCH/'u09').glob('06f-*.npz')) if label=='u09' else ARCH/label/'segment.npz'
def history(label):
    files=[]
    expected=None
    while label!='u09':
        f=source(label)
        assert f not in files
        assert expected is None or digest(f)==expected
        data=np.load(f)
        meta=json.loads(str(data['summary']))
        assert digest(f.parent/'src/SHA256SUMS')==meta['build']
        for line in (f.parent/'src/SHA256SUMS').read_text().splitlines():
            sha,name=line.split(maxsplit=1)
            assert digest((ROOT if name.startswith('../') else f.parent/'src')/name)==sha
        files.append(f)
        label=meta['source']
        expected=meta['parent']
    assert digest(source(label))==SEALED
    assert expected in (None,SEALED)
    return files[::-1]

def replay(label):
    import pad_service as service
    m=load()
    d=mj.MjData(m)
    files=history(label)
    spec=mj.mjtState.mjSTATE_INTEGRATION
    cache=np.load(ARCH/'u09'/('resume-'+SEALED+'.npz'))
    mj.mj_setState(m,d,cache['state'],spec)
    row=np.load(source('u09'))['rows'][-1]
    d.ctrl[:]=row[m.nq:]
    mj.mj_step(m,d)
    assert np.array_equal(d.qpos,row[:m.nq])
    t=211841
    assert round(d.time*1000)==t
    details=[]
    for path in files:
        data=np.load(path)
        meta=json.loads(str(data['summary']))
        rows=data['rows']
        assert meta['start']==t
        if t==service.AT:
            assert service.attach(m,d)==meta['program_install']
        assert all(('pin' not in g['phase'] or g['phase']=='fit_stack_pinch') for _,k,g in meta['actions'] if k=='decision')
        for row in rows:
            d.ctrl[:]=row[m.nq:]
            mj.mj_step(m,d)
            t+=1
            assert np.array_equal(d.qpos,row[:m.nq]),t
            assert np.array_equal(d.eq_active,service.active(m) if t>service.AT else m.eq_active0)
        assert t==meta['end']
        details.append(dict(file=path.parent.name,start=meta['start'],end=t,sha=digest(path),steps=len(rows)))
        print(details[-1],flush=True)
    record=dict(prefix=SEALED,segments=details,ms=t,program_install=meta.get("program_install"),other_constraints_unchanged=True)
    (ARCH/label/'continuous.json').write_text(json.dumps(record,indent=2))
if __name__=='__main__':replay(sys.argv[1])
