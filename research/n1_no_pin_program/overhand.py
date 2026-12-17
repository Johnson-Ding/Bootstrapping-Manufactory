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
        a.goal.grip[:]=[.131,.308,.179] if grip is None else grip
        if step in ('above','install','open','clear'):a.goal.grip[1]=-.17
        return a
    if status!='achieved':return stop('unwind path '+status)
    if tool.load[2]<.1:return stop('driver contact lost')
    seat=f.base+[19.5,-22.,0.]
    R=rotation([0.,0.,ANGLE])@rotation(TRIM)
    tcp=seat-R@CONTACT
    if p not in ('fit_fast_unwind_open','fit_fast_unwind_clear'):
        if min(hand.load[0],hand.load[2])<.095 and min((np.array([.131,.308,.179])-hand.flex)[[0,2]])<.003:
            return stop('unconfirmed fastener grip')
    if p in ('fit_fast_turn','fit_fast_unwind_clock'):
        # The final arm joint is already close to its positive stop. Accumulate
        # a negative turn in increments shorter than pi above all parts.
        stage='clock' if p=='fit_fast_turn' else 'around'
        return move(stage,hand.xyz,hand.R@rotation([0.,0.,-1.68]))
    if p=='fit_fast_unwind_around':
        return move('up',hand.xyz,R)
    if p=='fit_fast_unwind_up':
        return move('high',tcp+[11.,10.,156.],R)
    if p=='fit_fast_unwind_high':
        return move('above',tcp+[8.,7.,12.],R,speed=95)
    if p=='fit_fast_unwind_above':
        return move('install',tcp+[.35,1.15,5.7],R,speed=25)
    if p=='fit_fast_unwind_install' and max(hand.load)<4.:
        return move('open',hand.xyz,R,[.084,.308,.145],25,200)
    if p=='fit_fast_unwind_open':
        return move('clear',hand.xyz+[14,12,69],R,[.06,.308,.13],65,200)
    return stop('inspect second fastener '+p)
