"""Independent contact diagnostics for sealed M3 development continuations."""
import hashlib, json, sys
from live import ROOT,load,mj,np
from offline import Exam,FINGERS
from experiments.bh03_open_exam import pose

class ContactTrace(Exam):
    def lock(self,d,k):
        self.emit(d,k,measured_only=True)

def inspect(path,second=False,paired=False):
    saved=np.load(path)
    meta=json.loads(str(saved['summary']))
    links=[v for _,k,v in meta['actions'] if k=='verified_continuation']
    start=next(i for i,v in enumerate(links) if v['path'].startswith('t201-tilt/' if paired else 't148-tilt/' if second else 't123-clear/'))
    pieces=[]
    for v in links[start:]:
        src=ROOT/'evidence'/v['path']
        assert hashlib.sha256(src.read_bytes()).hexdigest()==v['sha']
        pieces.append(np.load(src)['rows'][:v['ms']])
    pieces[0]=pieces[0][-1:]
    pieces.append(saved['rows'])
    archive=ROOT/'evidence'/links[start]['path']
    state=np.load(ROOT/'evidence'/(archive.stem+'.resume.npz'))['state']
    m=load()
    d=mj.MjData(m)
    mj.mj_setState(m,d,state,mj.mjtState.mjSTATE_INTEGRATION)
    events=[]
    judge=ContactTrace(m,events.append)
    for j,b in enumerate(m.geom_bodyid):
        name=m.body(m.body_weldid[b]).name
        if name in (*FINGERS,'product_f1'):judge.names[j]=name
    out=[]
    for rows in pieces:
        for row in rows:
            d.ctrl[:]=row[m.nq:]
            mj.mj_step(m,d)
            assert np.array_equal(d.qpos,row[:m.nq]) and np.array_equal(d.eq_active,m.eq_active0)
            judge.update(d)
            t=round(d.time*1000)
            if t%5==0:
                x,Q=pose(d,'screw_3' if paired else 'screw_4' if second else 'screw_5','spindle')
                dx=x*1e3+Q@[0,0,-136.]
                inner=[]
                if paired:
                    y,B=pose(d,'screw_2','spindle')
                    inner=[Q[2,2],*(y*1e3+B@[0,0,-136.]),B[2,2]]
                out.append([t,*dx,*inner,*judge.prev,*judge.seconds,*judge.credit])
    assert t==meta['end']
    print(path.parent.name,events,judge.seconds,judge.credit)
    np.savez(path.with_name(('paired-' if paired else 'second-' if second else 'thread-')+path.name),events=json.dumps(events),measures=np.array(out))
if __name__=='__main__':
    second='--second' in sys.argv
    for folder in (a for a in sys.argv[1:] if not a.startswith('--')):
        inspect(next((ROOT/'evidence'/folder).glob('06f*.npz')),second,'--paired' in sys.argv)
