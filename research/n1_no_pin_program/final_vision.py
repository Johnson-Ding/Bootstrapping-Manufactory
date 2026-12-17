"""Current head RGB-D only. Fit the exposed top face of each orange mounting shoe."""
from dataclasses import replace
import hashlib
import numpy as np
from brain import MOUNTS
from perception import colors
from sense25 import cloud


def fit_shoes(base, xyz, orange, dark=None):
    # Orange pixels identify the flange. Include antialiased edge pixels only
    # at the same measured plane, retaining an independent estimate of position.
    near = np.abs(xyz[:,:,2]-base[2]-5)<.85
    top = xyz[near]
    color = orange[near]
    found = {}
    for name,delta in MOUNTS.items():
        region = np.all(np.abs(top[:,:2]-base[:2]-delta[:2])<[28,25],axis=1)
        q = top[region]
        if len(q)<5 or np.count_nonzero(color[region])<2:
            continue
        span = np.ptp(q[:,:2],axis=0)
        center = (q.min(0)+q.max(0))/2
        center[2] -= 5
        if (span[0]>=38 and span[1]>=32 and np.count_nonzero(color[region])>=5
                and np.all(np.ptp(q[color[region],:2],axis=0)>=[12,28])):
            found[name] = center
        elif dark is not None and span[0]>=34 and span[1]<5:
            # When the housing hides the back, require an observed long front
            # edge AND the independent 26 mm drive roof at its measured height.
            # Use the 40 mm flange depth to translate the edge to the centre.
            center[1] = np.median(q[:,1])+20.
            local = xyz-center
            roof = local[dark & (abs(local[:,:,2]-37)<.5) &
                         (abs(local[:,:,0])<16) & (abs(local[:,:,1])<20)]
            if (len(roof)>=5 and np.ptp(roof[:,0])>=15 and np.ptp(roof[:,1])>=5
                    and min(roof[:,1])<-13 and max(roof[:,0])>5 and min(roof[:,0])<-5):
                found[name] = center
    return found


def inspect(obs,rgb,z,calibration):
    digest = hashlib.sha256(rgb.tobytes()+z.tobytes()).hexdigest()
    p = obs.points.copy()
    if 'palm_face' in p:
        xyz = cloud(dict(z=z,**calibration))
        masks = colors(rgb)
        shoes = fit_shoes(p['palm_face'],xyz,masks['orange'] | masks['shoe'],masks['dark'])
        for k,v in shoes.items():
            p['mount_'+k] = v
    return replace(obs,points=p,head_digest=digest)


def current_view(obs):
    p = obs.points.copy()
    # Discard tray detections and the gold pin/contacts detector at the bench.
    for k in ('base',*MOUNTS):
        p.pop(k,None)
        key = 'palm_face' if k=='base' else 'mount_'+k
        if key in p:
            p[k] = p[key]
    return replace(obs,points=p)
