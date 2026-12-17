"""Find the fallen module from a vertical shoe rim and the matching housing."""
import numpy as np
from goal_harness import norm,rotation,logrot
from runtime import Request

def tray(xyz,masks,out):
    x,y,z=xyz.transpose(2,0,1)
    region=(x>190)&(x<635)&(y>375)&(y<650)&(z>783)&(z<905)
    for name in ('shoe','mint','ivory','teal','dark','orange'):
        pts=xyz[masks[name]&region]
        if len(pts):out['tray_'+name]=pts

def recover(f,b,o,status):
    p=b.phase
    h=o.hands['left']
    def move(s,x,r,grip=-.15,speed=144,dwell=90,head=(.51,.93)):
        return b.move(o,'fit_recover_'+s,x,side='left',rot=r,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'opposition':[0.,0.]},watch='')
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    if status!='achieved':return stop('recovery '+status)
    if p=='fit_tool_pair_next_free':
        b.stage='f1'
        return move('gate',[255.,375.,1007.],[0.,-.7,0.])
    if p=='fit_recover_gate':
        return move('view',[244.,550.,1100.],[0.,-1.20,0.],head=(.52,.96),dwell=355)
    if p=='fit_recover_view':
        return move('scan',h.xyz,logrot(h.R),head=(.50,1.10),dwell=240)
    if p=='fit_recover_scan':
        return move('inspect',h.xyz,logrot(h.R),head=(.52,.84),dwell=295)
    if p=='fit_recover_inspect':
        rim=o.points.get('tray_shoe',np.empty((0,3)))
        rim=rim[(rim[:,2]>823)&(rim[:,2]<831)]
        if len(rim)<4:return stop('unconfirmed shoe rim')
        median=np.median(rim,0)
        rim=rim[np.linalg.norm(rim-median,axis=1)<28]
        if len(rim)<4 or np.ptp(rim[:,1])<17:return stop('insufficient vertical rim extent')
        v=np.linalg.svd(rim[:,:2]-rim[:,:2].mean(0),full_matrices=False)[2][0]
        if v[1]<0:v=-v
        f.yaw=float(np.arctan2(-v[0],v[1]))
        f.axes=rotation([0.,0.,f.yaw])@rotation([0.,-.117,0.])
        center=(rim.max(0)+rim.min(0))*.5
        f.foot=center+f.axes@[2.5,1.,-24.]
        f.grasp=f.foot+f.axes@[-50.,0.,12.]
        f.turn=logrot(f.axes)
        print('estimated foot',f.foot,'grasp',f.grasp,'turn',f.turn)
        return move('over',f.grasp+[0.,0.,109.],f.turn,-.185)
    if p=='fit_recover_over':return move('lower',f.grasp,f.turn,-.185,72)
    if p=='fit_recover_lower':
        a=move('hold',h.xyz,f.turn,.1,20,210)
        a.goal.grip[:]=[.13,-.012,-.004]
        return a
    if p=='fit_recover_hold':
        a=move('test',h.xyz+[0,0,22],f.turn,.1,35,120)
        a.goal.grip[:]=[.13,-.012,-.004]
        return a
    if p in ('fit_recover_test','fit_recover_lift','fit_recover_out','fit_recover_in'):
        if h.load[2]<.10 or max(h.load[:2])<.10:return stop('lost contact')
        def carry(s,x,r,speed=149):
            a=move(s,x,r,.1,speed,100,head=(0,.93))
            a.goal.grip[:]=[.13,-.012,-.004]
            return a
        if p=='fit_recover_test':
            return carry('lift',h.xyz+[0,0,135],logrot(h.R),112)
        if p=='fit_recover_lift':
            return carry('out',[240,432,984],logrot(h.R))
        if p=='fit_recover_out':
            return carry('in',[240,137,997],logrot(h.R))
        if p=='fit_recover_in':
            return carry('rotate',[346.,58.,1044.],[-2.18,.11,2.2],96)
    if p in ('fit_recover_rotate','fit_recover_high','fit_recover_place','fit_recover_open'):
        if p=='fit_recover_rotate':
            if 'palm_face' not in o.points:return stop('palm edge hidden')
            f.base=o.points['palm_face']
        r=[-2.184,.318,2.01]
        target=f.base+[-28.11,36.39,0.]-rotation(r)@[50.42,5.25,-6.66]
        if p=='fit_recover_place':
            return move('open',h.xyz,logrot(h.R),-.18,30,215,head=(0,.92))
        if p=='fit_recover_open':
            return move('observe',h.xyz+[-103,32,31],logrot(h.R),-.18,86,155,head=(0,.92))
        if h.load[2]<.1 or max(h.load[:2])<.1:return stop('lost module')
        high=p=='fit_recover_rotate'
        a=move('high' if high else 'place',target+[0,0,68 if high else .8],r,.1,132 if high else 72,90,head=(0,.92))
        a.goal.grip[:]=[.13,-.012,-.004]
        return a
    return stop('inspect recovery '+p)
