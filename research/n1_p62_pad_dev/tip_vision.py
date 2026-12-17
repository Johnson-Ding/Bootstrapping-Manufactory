"""Fit the visible circular end face of the driver using calibrated RGB-D only."""
import numpy as np

def estimate(xyz,masks,hand):
    p=xyz[masks['orange']|masks['shoe']|masks['gold']]
    p=p[(np.linalg.norm(p-hand.xyz,axis=1)<85)&(p[:,2]>hand.xyz[2]+7)]
    if not 14<=len(p)<=450:return
    # Reject the rim's vertical edge and nearby fingers before refining the face.
    a,b,c=p[np.random.default_rng(19).integers(len(p),size=(3,110))]
    u=np.cross(b-a,c-a)
    u/=np.maximum(1.e-7,np.linalg.norm(u,axis=1,keepdims=True))
    ok=(abs(u[:,2])>.75)
    if not ok.any():return
    near=np.abs(p@u[ok].T-(a[ok]*u[ok]).sum(1))<.13
    q=p[near[:,near.sum(0).argmax()]]
    if len(q)<14:return
    ref=q.mean(0)
    _,s,R=np.linalg.svd(q-ref,full_matrices=False)
    if s[1]<12:return
    normal=R[-1]*np.sign(R[-1,2])
    if normal[2]<.75:return
    # Smallest enclosing circle of visible face. A partial arc biases the result.
    face=(q-ref)@R[:2].T
    center=np.zeros(2)
    for k in range(1,61):
        far=face[np.argmax(((face-center)**2).sum(1))]
        center+=(far-center)/(k+1)
    r=np.linalg.norm(face-center,axis=1).max()
    if not 14<r<20:return
    cap=ref+np.array(center)@R[:2]
    return np.r_[cap,normal,cap-186*normal,r,len(q)]
