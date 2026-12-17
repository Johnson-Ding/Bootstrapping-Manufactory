"""Read sealed episodes only. Compare relative motion with pad CAD."""
import json,sys
from pathlib import Path
import numpy as np
from nail_model import load,mj
from goal_harness import rotation,logrot
def score(label):
    path=next((Path('../evidence')/label).glob('06f-*.npz'))
    data=np.load(path)
    rows=data['rows']
    meta=json.loads(str(data['summary']))
    m=load()
    d=mj.MjData(m)
    begin=meta['end']-len(rows)
    a=d.body('sense_pad')
    b=d.body('printed_link')
    target=rotation([np.radians(108),0,0])
    res=[]
    for j,row in enumerate(rows[-5200:]):
        d.qpos[:]=row[:m.nq]
        mj.mj_kinematics(m,d)
        x=b.xmat.reshape(3,3).T@(a.xpos-b.xpos)*1000-[0,-17.3314,99.4494]
        r=np.degrees(logrot(target.T@b.xmat.reshape(3,3).T@a.xmat.reshape(3,3)))
        res.append([meta['end']-5199+j,np.linalg.norm(x),np.linalg.norm(r),*x,*r,*np.degrees(logrot(b.xmat.reshape(3,3)))])
    res=np.array(res)
    print('best',res[np.argmin(res[:,1]+.3*res[:,2])].round(2))
    print('first',res[0].round(2))
    print('last',res[-1].round(2))
    print('pose samples',np.sum((res[:,1]<=1.2)&(res[:,2]<=4)))
if __name__=='__main__':score(sys.argv[1])
