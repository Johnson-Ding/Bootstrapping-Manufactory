"""Mount parts that are independent of the tactile insert, with the other hand clear."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def points(xyz,masks,out):
    x,y,z=xyz.transpose(2,0,1)
    top=xyz[(x>340)&(x<680)&(abs(y)<150)&(abs(z-875)<.20)]
    if len(top)>80:
        tile=top[abs(top[:,0]-np.median(top[:,0]))<76]
        if len(tile)>80 and np.all(abs(np.ptp(tile,0)[:2]-[112,142])<5):
            out['palm_face']=(tile.max(0)+tile.min(0))*.5
    from recover import tray
    tray(xyz,masks,out)
    from fastener import visible
    visible(xyz,masks,out)
    for name,mask in [('tip',masks['teal']&(z>862)&(z<913)),('plate',masks['shoe']&(abs(z-790)<1)),('shell',masks['ivory']&(z>829)&(z<913)),('housing',masks['dark']&(z>790)&(z<820))]:
        q=xyz[mask&(x>290)&(x<756)&(y< -365)&(y> -630)]
        if len(q)>=2:
            out['thumb_'+name]=(q.min(0)+q.max(0))*.5
            out['span_'+name]=np.ptp(q,0)

class Palm:
    def __init__(self,base):
        self.base=base
    def step(self,b,o,status):
        h=o.hands['right']
        p=b.phase
        if 'palm_face' in o.points:self.base=o.points['palm_face']
        if 'thumb_plate' in o.points and norm(o.points['span_plate']-[50,44,0])<11:
            self.pick=o.points['thumb_plate']-[0,0,5]
        def move(name,x,rot=None,f=-.16,speed=150,dwell=85,head=(-.51,.96)):
            a=b.move(o,'fit_mount_'+name,x,side='right',grip=f,rot=logrot(h.R) if rot is None else rot,speed=speed,dwell=dwell,aux={'head':list(head)},watch='')
            if f>0:
                if name=='grip':self.command=np.array([-.045,.12,.015])
                a.goal.grip[:]=self.command.tolist()
            return a
        def stop(why):
            b.reason=why
            return Request('blocked',why,(p,status))
        if p=='fit_mount_inspect' or hasattr(self,'fast'):
            if not hasattr(self,'fast'):
                from fastener import Fastener
                self.fast=Fastener(self.base)
            return self.fast.step(b,o,status)
        if p in ('fit_mount_clearance','fit_pad_lift'):
            b.stage='thumb'
            return move('scan',h.xyz+[20,-125,75],[-.15,-.53,0],dwell=400)
        if p=='fit_mount_scan' and hasattr(self,'pick') and self.base is not None:
            self.R=logrot(rotation([0,0,-.17])@rotation([0,-1.25,0]))
            self.offset=np.array([2.,0.,52.])
            self.grasp=self.pick+self.offset
            return move('over',self.grasp+[-55,0,166],self.R,-.19)
        if p=='fit_mount_over' and status=='achieved':
            return move('side',self.grasp+[-49,8,0],self.R,-.19,100)
        if p=='fit_mount_side' and status=='achieved':
            return move('slide',self.grasp,self.R,-.19,75)
        if p=='fit_mount_slide' and norm(self.grasp-h.xyz)<5:
            return move('grip',h.xyz,self.R,.1,36,215)
        if p=='fit_mount_grip':
            return move('probe',h.xyz+[0,0,23],self.R,.1,45,95)
        if p=='fit_mount_probe' and (max(h.load[:2])>.1 and h.load[2]>.1):
            self.command+=np.array([.013,.015,.023])
            return move('lift',h.xyz+[0,0,115],self.R,.1,159)
        if p=='fit_mount_lift' and (max(h.load[:2])>.1 and h.load[2]>.1):
            self.correct=rotation([-.045,.115,.015])
            self.R=logrot(self.correct@rotation(self.R))
            self.goal=self.base+[0,-36,0]+self.correct@[-1.6,-3.25,54.]
            return move('carry',self.goal+[0,0,37],self.R,.1,159,head=(0,.92))
        if p=='fit_mount_carry' and (max(h.load[:2])>.1 and h.load[2]>.1):
            return move('lower',self.goal+[0,0,-.55],self.R,.1,89,head=(0,.92))
        if p=='fit_mount_lower':
            return move('release',h.xyz,self.R,-.19,40,180,head=(0,.92))
        if p=='fit_mount_release':
            return move('inspect',h.xyz+[-107,16,28],self.R,-.19,95,head=(0,.92))
        return stop('inspect thumb '+p)
