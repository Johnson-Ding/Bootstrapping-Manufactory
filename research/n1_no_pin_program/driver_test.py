"""After-run independent fastener alignment check."""
from diagnostics import *
path=next((Path('../evidence')/sys.argv[1]).glob('06f-*.npz'))
data=np.load(path)
rows=data['rows']
meta=json.loads(str(data['summary']))
m=load()
d=mj.MjData(m)
begin=meta['end']-len(rows)
for t,k,g in meta['actions']+[(meta['end'],'decision',dict(phase='end'))]:
    if k!='decision' or t<162000:continue
    d.qpos[:]=rows[t-begin-1,:m.nq]
    mj.mj_forward(m,d)
    a=d.body('power_driver')
    x=d.site('right_tcp').xpos
    b=d.body('BH_thumb')
    R=d.xmat[m.site('right_tcp').bodyid[0]].reshape(3,3)
    A=a.xmat.reshape(3,3)
    contacts=set()
    for c in d.contact:
        names=[m.body(m.body_weldid[m.geom_bodyid[i]]).name for i in c.geom]
        if any('right' in v for v in names):contacts.add(tuple(m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in c.geom))
    head=d.body('screw_5')
    tip=(a.xpos-head.xpos)*1000-A[:,2]*136
    print(t,g['phase'],(a.xpos*1000).round(1),np.degrees(logrot(A)).round(2),'local',(R.T@(a.xpos-x)*1000).round(2),np.degrees(logrot(R.T@A)).round(2),'tip',tip.round(2),'turn',round(d.joint('turn_5').qpos[0],4),contacts)
