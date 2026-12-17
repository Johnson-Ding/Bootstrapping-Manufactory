"""Scan, pick and insert fasteners by palm bearings and opposing fingertip pressure."""
import numpy as np
from goal_harness import rotation,logrot,norm
from handle import BASIS

def targets(w,z):
    u=w.rays@BASIS
    u=u[u[:,2]<-.3]
    p=w.origin+u*((z-w.origin[2])/u[:,2])[:,None]
    p=p[(p[:,1]>500)&(p[:,1]<850)&(p[:,0]>215)&(p[:,0]<710)]
    out=[]
    while len(p):
        d=np.linalg.norm(p-p[0],axis=1)<8.
        q=p[d];p=p[~d]
        if len(q)>=2:out.append((len(q),(q.max(0)+q.min(0))*.5))
    return out

def fasten(f,b,o,phase,status):
    h=o.hands['left']
    def go(step,p,R=None,speed=137,dwell=100):
        g=b.move(o,'fit_link_pinpadshoedigitbolt'+step,p,side='left',rot=logrot(f.tool_R if R is None else R),grip=-.16,speed=speed,dwell=dwell,aux={'opposition':[f.bolt_yaw,0.],'head':[.51,.91]},watch='')
        g.goal.grip[:]=f.bolt_grip
        return g
    if phase=='digitwithdraw':
        b.stage='seat4'
        f.sidepick=b.select(o,dict(task='Survey M3 screw row behind module bench after thumb placement. Choose pickup approach at a free end, avoid touching the other screws or the door.',palm=f.deck,target=f.socket,lane=f.route),[dict(method='leftmost available isolated screw'),dict(method='rightmost screw for side access')]) if b.select else 0
        f.bolt_yaw=.1
        f.bolt_grip=[-.122,-.12,-.12]
        f.tool_R=rotation([0,-.63,.38])
        return go('arc',[f.edge_x-86.,f.mount[1]-222.,1126],speed=158)
    if phase=='digitboltarc':
        print('arc',h.xyz,status)
        return go('outer',[f.edge_x-74.,f.mount[1]+21.,1060.],speed=154)
    if phase=='digitboltouter':
        return b.move(o,'fit_fast_view',f.mount+[-212,115,264],side='left',rot=[0,-1.15,0],grip=-.16,speed=140,dwell=197,aux={'head':[.51,.90],'opposition':[.05,0.]},watch='')
    if phase=='digitboltsurvey':
        f.seen=targets(o.search.silver,f.mount[2]+4.)
        yellow=targets(o.search.gold,f.mount[2]+1.)
        row=[]
        for n,p in f.seen:
            if n>10 or not any(norm(a[:2]-p[:2])<3.2 for k,a in yellow):continue
            friends=[a for k,a in f.seen if abs(a[1]-p[1])<2 and abs((abs(a[0]-p[0])+17)%34-17)<2 and 30<abs(a[0]-p[0])<174]
            if friends:
                cluster=np.array([p,*friends])
                offset=np.round((cluster[:,0]-p[0])/34.)
                row.append(np.array([np.mean(cluster[:,0]-34*offset),np.mean(cluster[:,1]),p[2]]))
        print('row',row)
        if row:
            f.screw=sorted(row,key=lambda p:p[0])[-1 if f.sidepick else 0]
            f.tool_R=rotation([0,0,.46])@rotation([0,-.063,0])@rotation([0,0,.37])
            f.bolt_grip=[.081,.318,.081]
            f.aim=f.screw-rotation([0,0,.46])@np.array([-16.4,-5.06,-16.87 if f.route=='tilt' else -16.21])
            return go('above',f.aim+[0,0,44],speed=124)
    if phase=='digitboltabove' and status=='achieved':
        return go('close',f.aim,speed=36,dwell=205)
    if phase=='digitboltclose' and norm(h.xyz-f.aim)<3:
        f.correction=b.select(o,dict(task='Back turn screw before placement. Choose reverse twist angular amplitude with axial preload against bench. Do not topple screw.',lane=f.route,tcp=h.xyz,load=h.load),[dict(radians=.21),dict(radians=.35)]) if b.select else 0
        f.bolt_grip=[.139,.318,.139] if f.route=='tilt' else [.148,.318,.148]
        return go('grip',f.aim,speed=20,dwell=80)
    if phase=='digitboltgrip':
        f.contact=h.xyz+[0,0,-(.60 if f.route=='tilt' else 1.16)]
        return go('weight',f.contact,speed=7,dwell=100)
    if phase=='digitboltweight':
        pivot=f.contact+[-12.65,-12.4,0]
        twist=rotation([0,0,.35 if f.correction else .21])
        f.tool_R=twist@f.tool_R
        f.contact=pivot+twist@(f.contact-pivot)
        return go('wind',f.contact,speed=13,dwell=90)
    if phase=='digitboltwind':
        return go('lift',f.contact+[0,0,16],speed=32,dwell=160)
    if phase=='digitboltlift' and min(h.load[0],h.load[2])>.01:
        return go('reach',h.xyz+[0,0,91],speed=99)
    if phase=='digitboltreach':
        f.inner=b.select(o,dict(task='Carry one lifted M3 fastener around gate and aim at the outer hole of thumb flange. Minimize vibration and avoid brushing wiring and frame.',lane=f.route,location=h.xyz,load=h.load,goal=f.socket),[dict(route='pass close to gate edge then descend'),dict(route='wider path around gate then descend')]) if b.select else 0
        f.via=f.edge_x-(59. if f.inner else 33.)
        return go('back',[f.via,f.mount[1]+44.,964.],speed=131)
    if phase=='digitboltback' and min(h.load[0],h.load[2])>.01:
        return go('gate',[f.via,f.deck[1]+213.,992.],speed=129)
    if phase=='digitboltgate' and min(h.load[0],h.load[2])>.01:
        f.tool_R=rotation([0,0,.23])@rotation([.146,.244,0])@f.tool_R if f.route=='tilt' else f.tool_R
        return go('palm',f.socket+[82.,64.,175.],speed=138)
    if phase=='digitboltpalm' and min(h.load[0],h.load[2])>.01:
        f.socket_tip=f.socket+[19.5,14.,0.]
        f.insertion=f.socket_tip-f.tool_R@np.array([-20.,0.,-23.])
        return go('pilot',f.insertion+[0,0,48.],speed=73)
    return go('wait',h.xyz,h.R,dwell=986)
