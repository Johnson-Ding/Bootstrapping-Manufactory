"""Sealed kinematic diagnostic. Dynamics and receipts are checked by score_no_pin."""
from diagnostics import *
def inspect(label):
    path=next((Path('../evidence')/label).glob('06f-*.npz'))
    data=np.load(path)
    rows=data['rows']
    meta=json.loads(str(data['summary']))
    m=load()
    d=mj.MjData(m)
    begin=meta['end']-len(rows)
    print('ms, tip relative to screw, driver tilt, screw base yaw, turn, feed, left contacts, bit contacts')
    for t in range(175200,meta['end'],250):
        d.qpos[:]=rows[t-begin-1,:m.nq]
        mj.mj_forward(m,d)
        a=d.body('spindle')
        b=d.body('screw_5')
        tip=b.xmat.reshape(3,3).T@((a.xpos-b.xpos)*1000-a.xmat.reshape(3,3)[:,2]*136)
        contacts=set()
        for c in d.contact:
            names=[m.body(m.body_weldid[m.geom_bodyid[i]]).name for i in c.geom]
            if any('left' in v or v=='spindle' for v in names):contacts.add(tuple(names))
        print(t,tip.round(2),np.degrees(logrot(d.body('power_driver').xmat.reshape(3,3)))[:2].round(1),round(np.degrees(logrot(d.body('BH_M3_5').xmat.reshape(3,3)))[2],1),round(d.joint('turn_5').qpos[0],4),round(d.joint('feed_5').qpos[0]*1000,3),contacts)
if __name__=='__main__':inspect(sys.argv[1])
