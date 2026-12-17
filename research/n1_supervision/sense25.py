import numpy as np
def cloud(d):
    z=d['z'];f=120/np.tan(np.deg2rad(d['fovy'][0]/2))
    v,u=np.indices(z.shape)
    return 1000*(d['position']+np.stack([(u-159.5)*z/f,(119.5-v)*z/f,-z],-1)@d['rotation'].reshape(3,3).T)

def orange(im):
    r,g,b=im.transpose(2,0,1)
    return (r>210)&(g>118)&(g<205)&(b<72)

def handle(d):
    q=cloud(d)[orange(d['rgb'])]
    x,y,z=q.T
    q=q[(x>300)&(x<800)&(y<-180)&(y>-560)&(z>817)&(z<1060)]
    if len(q)<18:return
    q=q[np.linalg.norm(q-np.median(q,0),axis=1)<70]
    if len(q)<18:return
    axis=np.array([1.,0,1])/np.sqrt(2)
    top=np.median(q,0)
    top[1]=np.mean(np.percentile(q[:,1],[2,98]))
    top+=axis*(np.mean(np.percentile(q@axis,[2,98]))-top@axis)
    return top
