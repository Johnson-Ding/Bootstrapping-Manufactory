"""Turn the wrist away from the upper joint stop before entering the thumb area."""
import numpy as np
from goal_harness import rotation,logrot,norm
from runtime import Request
ANGLE=1.002
TRIM=[.087,.144,0.]
CONTACT=[-21.5,1.,-22.]

def approach(f,b,o,status):
    hand=o.hands['left']
    tool=o.hands['right']
    p=b.phase
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    def move(step,x,R,grip=None,speed=117,dwell=85):
        a=b.move(o,'fit_fast_unwind_'+step,x,side='left',grip=.13,rot=logrot(R),speed=speed,dwell=dwell,aux={'head':[0,.94],'opposition':[.45,0.]},watch='')
        a.goal.aux['product']=[0.,-.24,-.24,getattr(f,'index',0.)]
        a.goal.grip[:]=[.131,.308,.179] if grip is None else grip
        if step in ('index','head','high','outside','far','above','install','open','clear'):a.goal.grip[1]=-.17
        return a
    if status!='achieved':
        if p=='fit_fast_unwind_ready':
            return move('clock',hand.xyz,hand.R@rotation([0.,0.,-1.68]))
        if p=='fit_fast_unwind_up':
            return move('alternate',hand.xyz+[-59.,31.,45.],hand.R)
        return stop('unwind path '+status)
    if tool.load[2]<.1:return stop('driver contact lost')
    seat=f.base+[0.,-36.,0.]+rotation([0,0,getattr(f,'index',0.)])@[19.5,14.,0.]
    R=rotation([0.,0.,getattr(f,'angle2',ANGLE)])@rotation(TRIM)
    if p=="fit_fast_unwind_index":f.angle2=.323 if b.lane=="tilt" else .372
    if hasattr(f,"index"):R=rotation([0.,0.,f.angle2])@rotation([.17,.107,0.])
    tcp=seat-R@CONTACT
    if p not in ('fit_fast_unwind_install','fit_fast_unwind_open','fit_fast_unwind_clear'):
        if min(hand.load[0],hand.load[2])<.095 and (max(hand.load[0],hand.load[2])<.105 or hand.load[2]<.06) and min((np.array([.131,.308,.179])-hand.flex)[[0,2]])<.003:
            return stop('unconfirmed fastener grip')
    if p=='fit_fast_turn':
        f.access=b.select(o,dict(task='Place second M3 on opposite corner of thumb flange. Keep driver clear. Select a high approach with elbow reserve, avoid fingers near palm.',held=hand.xyz,load=hand.load,driver=tool.xyz,goal=seat),[dict(method='direct rotation overhead'),dict(method='retract and rotate')]) if b.select else 0
        if f.access:
            return move('near',hand.xyz+[-51,29,37],hand.R)
        return move('ready',hand.xyz+[0.,0.,17.],R)
    if p=='fit_fast_unwind_near':
        return move('ready',hand.xyz,R)
    if p in ('fit_fast_unwind_ready','fit_fast_unwind_alt'):
        return move('high',tcp+[20.,8.,164.],R)
    if p=='fit_fast_unwind_alternate':
        return move('alt',hand.xyz,R)
    if p in ('fit_fast_unwind_clock',):
        # The final arm joint is already close to its positive stop. Accumulate
        # a negative turn in increments shorter than pi above all parts.
        stage='around'
        return move(stage,hand.xyz,hand.R@rotation([0.,0.,-1.68]))
    if p=='fit_fast_unwind_around':
        return move('up',hand.xyz,R)
    if p=='fit_fast_unwind_up':
        return move('high',tcp+[11.,10.,156.],R)
    if p=='fit_fast_unwind_high':
        f.outer=b.select(o,dict(task='Use product actuators to open both neighboring fingers before second screw. Choose radial clearance above occupied joint, keep screen of grasp load.',goal=seat,load=hand.load,wrist=hand.xyz,lane=b.lane),[dict(mm=23),dict(mm=28)]) if b.select else 0
        f.angle2=-.12 if b.lane=='tilt' else -.34
        R=rotation([0,0,f.angle2])@rotation(TRIM)
        tcp=seat-R@CONTACT
        return move('outside',tcp+[-14.,-2.,153.],R,speed=100)
    if p=='fit_fast_unwind_outside':
        return move('far',tcp+[28. if f.outer else 23.,-8.,150.],R,speed=86)
    if p=='fit_fast_unwind_far':
        return move('above',tcp+[25.,-8.,12.],R,speed=77)
    if p=='fit_fast_unwind_above':
        travel=b.select(o,dict(task='Clear opposing motor before index of thumb turntable. Use slow rotation within stops, select amount, avoid slip.',lane=b.lane,load=hand.load,goal=seat,tool=tool.xyz),[dict(yaw=-.69),dict(yaw=-.735)]) if b.select else 0
        f.index=-.735 if travel else -.69
        f.angle2=.545 if b.lane=="tilt" else .416
        return move('index',hand.xyz+[-7.,-8.,4.],hand.R,speed=28,dwell=215)
    if p=='fit_fast_unwind_index':
        return move('head',tcp+[4.,2.2,12.],R,speed=34,dwell=120)
    if p=='fit_fast_unwind_head':
        return move('install',tcp+[-.16,1.62,4.52],R,speed=17)
    if p=='fit_fast_unwind_install' and norm(hand.xyz-tcp-[0,1.6,4.52])<1.2:
        return move('open',hand.xyz,R,[.092,.308,.133],25,200)
    if p=='fit_fast_unwind_open':
        return move('clear',hand.xyz+[11,-9,19],R,[.06,.308,.13],65,200)
    return stop('inspect second fastener '+p)
