from diagnostics import *
path=next((Path('../evidence')/sys.argv[1]).glob('06f-*.npz'))
data=np.load(path)
rows=data['rows']
meta=json.loads(str(data['summary']))
m=load()
d=mj.MjData(m)
begin=meta['end']-len(rows)
for t,k,g in meta['actions']+[(meta['end'],'decision',dict(phase='end'))]:
    if k!='decision' or t<114686:continue
    d.qpos[:]=rows[t-begin-1,:m.nq]
    mj.mj_forward(m,d)
    contacts=set()
    for c in d.contact:
        names=[m.body(m.body_weldid[m.geom_bodyid[i]]).name for i in c.geom]
        if any("right" in v or "BH_thumb" in v for v in names):contacts.add(tuple(m.geom(i).name or m.body(m.geom_bodyid[i]).name for i in c.geom))
    a=d.body('BH_thumb')
    x=d.site('right_tcp').xpos
    print(t,g['phase'],(a.xpos*1000).round(2),np.degrees(logrot(a.xmat.reshape(3,3))).round(2),((x-a.xpos)*1000).round(2),contacts)
