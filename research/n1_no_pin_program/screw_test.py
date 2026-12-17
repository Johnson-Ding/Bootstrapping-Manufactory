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
    if k!='decision' or t<135900:continue
    d.qpos[:]=rows[t-begin-1,:m.nq]
    mj.mj_forward(m,d)
    a=d.body('BH_M3_'+sys.argv[2]) if len(sys.argv)>2 else max([d.body('BH_M3_'+str(i)) for i in range(6)],key=lambda a:a.xpos[2])
    x=d.site('left_tcp').xpos
    b=d.body('BH_thumb')
    R=d.xmat[m.site('left_tcp').bodyid[0]].reshape(3,3)
    A=a.xmat.reshape(3,3)
    contacts=set()
    for c in d.contact:
        names=[m.body(m.body_weldid[m.geom_bodyid[i]]).name for i in c.geom]
        if any('left' in v for v in names):contacts.add(tuple(m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in c.geom))
    print(t,g['phase'],a.name,(a.xpos*1000).round(2),np.degrees(logrot(A)).round(1),'local',(R.T@(a.xpos-x)*1000).round(2),np.degrees(logrot(R.T@A)).round(1),contacts)
    if g['phase']=='end':
        print('axis',A[:,2].round(5),'slot_errors',[np.round(b.xmat.reshape(3,3).T@(a.xpos-b.xpos)*1000-np.array([19.5,14,0])*k,2) for k in [-1,1]])
