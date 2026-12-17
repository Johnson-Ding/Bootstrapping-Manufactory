"""Second fastener. Withdraw over the free edge before moving the driver."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request
ROT=[.161,.027,0]
def drive(f,b,o,status):
    p=b.phase
    h=o.hands['right']
    left=o.hands['left']
    seat=f.base+[19.5,-22.,0.]
    brace=f.base+[-71.,85.,27.]
    def move(s,x,r=ROT,side='right',speed=135,dwell=85,power=0.,head=(0.,.92)):
        return b.move(o,'fit_tool_pair_next_'+s,x,side=side,rot=r,grip=.21 if side=='right' else -.15,speed=speed,dwell=dwell,aux={'head':list(head),'power':[power],'product':[0,0,-.245 if side=='right' and s not in ('crossback','rack','down') else 0.,0]},watch='')
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    if p=='fit_tool_pair_next_release':
        return b.move(o,'fit_tool_pair_next_free',h.xyz+[0,0,130],side='right',rot=logrot(h.R),grip=-.17,speed=115,dwell=220,aux={'head':[-.51,1.]},watch='')
    if p=='fit_tool_pair_next_free':return stop('inspect return and clearance')
    if h.load[2]<.1:return stop('driver thumb contact lost')
    if p=='fit_tool_pair_next_forward':
        return move('settle',h.xyz,logrot(h.R),speed=8,dwell=170)
    if status!='achieved':return stop(p+' '+status)
    if p=='fit_fast_unwind_clear':
        return move('lift',left.xyz+[-8,-14,143],logrot(left.R),'left',speed=104)
    if p=='fit_tool_pair_next_lift':
        return move('away',f.base+[-112,190,200],[0.,0.,.45],'left',head=(.02,.95),dwell=215)
    if p=='fit_tool_pair_next_away':
        return move('brace',brace,[0,0,0],'left',speed=101,head=(0,.93))
    if p=='fit_tool_pair_next_brace' and norm(left.xyz-brace)<5.:
        return move('ready',f.base+[-131,-250,228])
    if p=='fit_tool_pair_next_ready':
        return move('wide',seat+[-23,-119,188.])
    if p=='fit_tool_pair_next_wide':
        return move('over',seat+[8.5,6.,184.])
    if p=='fit_tool_pair_next_over':
        return move('lower',seat+[8.5,6.,161.],speed=38)
    if p=='fit_tool_pair_next_lower':
        return move('seat',seat+[7.4,6.95,159.3],speed=9)
    if p=='fit_tool_pair_next_seat':
        return move('reverse',seat+[7.4,6.95,158.65],speed=5,dwell=455,power=-3.)
    if p=='fit_tool_pair_next_reverse':
        return move('off',h.xyz,logrot(h.R),speed=7,dwell=180)
    if p=='fit_tool_pair_next_off':
        b.stage='tight5'
        f.turn_speed=b.select(o,dict(task='Second fastener on thumb after backoff. Choose speed for axial seating with palm braced. Monitor grasp.',tool=h.xyz,load=h.load,support=left.xyz,seat=seat,lane=b.lane),[dict(speed=7),dict(speed=9)]) if b.select else 0
        f.bias=np.array([-.84,.53,1.65])
        f.spindle=h.xyz.copy()
        return move('align',f.spindle+f.bias,logrot(h.R),speed=7,dwell=95)
    if p=='fit_tool_pair_next_align':
        return move('seek',f.spindle+f.bias-[0.,0.,2.82],logrot(h.R),speed=5,dwell=620,power=-1.7 if b.lane=='tilt' else -2.6)
    if p=='fit_tool_pair_next_seek':
        return move('forward',f.spindle+f.bias+[.17,.28,-4.21],logrot(h.R),speed=5,dwell=7600,power=9. if f.turn_speed else 7.)
    if p=='fit_tool_pair_next_settle':
        return move('retract',h.xyz+[4.,5.,64.],logrot(h.R),speed=64)
    if p=='fit_tool_pair_next_retract':
        return move('clear',seat+[26,-121,222.])
    if p=='fit_tool_pair_next_clear':
        return move('unbrace',left.xyz+[-113,112,167],[0,-.28,0],'left',speed=123,dwell=280)
    if p=='fit_tool_pair_next_unbrace':
        return move('crossback',f.cap+[48.,205.,135.],[.223,-.012,0],head=(-.42,1.))
    if p=='fit_tool_pair_next_crossback':
        return move('rack',f.cap+[0.,-3.,97.],[.223,-.012,0],head=(-.51,.96))
    if p=='fit_tool_pair_next_rack':
        return move('down',f.cap+[0.,-3.,-35.],[.223,-.012,0],speed=75,head=(-.51,.96))
    if p=='fit_tool_pair_next_down':
        return b.move(o,'fit_tool_pair_next_release',h.xyz,side='right',rot=logrot(h.R),grip=-.17,speed=45,dwell=280,aux={'head':[-.51,1.]},watch='')
    return stop('inspect tool '+p)
