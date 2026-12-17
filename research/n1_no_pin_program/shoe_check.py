"""Sealed F1 diagnostic only."""
from chain import *
from goal_harness import logrot
from score_no_pin import pose

def inspect(label):
 data=np.load(source(label))
 meta=json.loads(str(data['summary']))
 rows=data['rows']
 m=load()
 d=mj.MjData(m)
 for t,k,g in meta['actions']+[(meta['end'],'decision',{'phase':'end'})]:
    if k!='decision' or t==meta['start']:continue
    d.qpos[:]=rows[t-meta['start']-1,:m.nq]
    mj.mj_forward(m,d)
    b=d.body('BH_f1')
    s=m.site('left_tcp')
    x=d.site('left_tcp').xpos
    R=d.xmat[s.bodyid[0]].reshape(3,3)
    A=b.xmat.reshape(3,3)
    print(t,g['phase'],'base',(1000*b.xpos).round(2),'local',(R.T@(b.xpos-x)*1000).round(2),'grasp rot',np.round(logrot(A.T@R),4))
    if g['phase']=='end':
        print('grasp',np.round(A.T@R,4))
        print('clearance',set(tuple(m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in c.geom) for c in d.contact if any('left' in m.body(m.geom_bodyid[i]).name or 'glass' in m.geom(i).name for i in c.geom)))
        X,Q=pose(d,'BH_palm','BH_f1')
        print('goal',(1000*X-[-28,36,0]).round(3),np.degrees(logrot(Q)).round(3))
if __name__=='__main__':inspect(sys.argv[1])
