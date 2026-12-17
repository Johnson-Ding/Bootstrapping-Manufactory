"""F2 fasteners. Keep the unlatched flange supported by gravity during tool pickup."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def run(f,b,o,status):
    p=b.phase
    h=o.hands['right']
    l=o.hands['left']
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    def move(n,x,rot=(0,0,0),grip=-.17,speed=149,dwell=105,head=(-.51,.96),side='right',power=0.,prod=(-.245,-.235,-.245,0.)):
        if getattr(b,'program_mode',False):
            if n in ('clear','scan','inspect','over','down','close','test','lift','cross','hover'):
                prod=(-.245,0.,-.245,0.)
            elif n in ('hold_curl','hold_left'):
                prod=(-.245,-.235,-.245,0.)
        return b.move(o,'fit_tool_f2_'+n,x,side=side,rot=rot,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'power':[power],'product':list(prod)},watch='')
    if status=='timeout' and p=='fit_tool_f2_hold_halt':return move('hold_halt',h.xyz,logrot(h.R),.21,8,270,(0,.90),prod=[-.245,-.055,-.245,0.])
    if p=='fit_tool_f2_stow_rest':return stop('inspect release')
    if p=='fit_tool_f2_stow_letgo':return move('stow_rest',h.xyz+[0,0,139],logrot(h.R),-.17,127,175,(-.51,.97),prod=[-.245,0.,-.245,0.])
    if status=='timeout' and p=='fit_tool_f2_hold_settle':return move('hold_settle',h.xyz,logrot(h.R),.21,6,420,(0,.9))
    if status=='timeout' and p=='fit_tool_f2_stow_base' and h.xyz[2]>933.:return move('stow_rackfit',[422,-544,931],[.196,-.066,0],.21,17,185,(-.51,.97),prod=[-.245,0.,-.245,0.])
    if p=='fit_tool_f2_stow_rackfit' and status=='timeout':return move('stow_upright',[423,-546,931],[.211,.026,0],.21,12,180,(-.51,.97),prod=[-.245,0.,-.245,0.])
    if p=='fit_tool_f2_stow_upright' and h.xyz[2]<934:return move('stow_letgo',h.xyz,logrot(h.R),-.17,37,280,(-.51,.97),prod=[-.245,0.,-.245,0.])
    if status!='achieved' and p!='fit_tool_f2_hold_brace':return stop(p+' '+status)
    if p=='fit_fast_check':
        b.stage='tight2'
        return move('clear',f.base+[-80,212,230],[0,-.28,-.83],side='left',head=(0.,.86))
    if 'tool_cap' in o.points:
        f.caps=getattr(f,'caps',[])+[o.points['tool_cap']]
    if p=='fit_tool_f2_clear':
        return move('scan',[345,-296,1135],[0,-.55,0],head=(-.51,.87),dwell=385)
    if p=='fit_tool_f2_scan':
        return move('inspect',h.xyz,logrot(h.R),head=(-.5,1.02),dwell=320)
    if p=='fit_tool_f2_inspect':
        if not getattr(f,'caps',[]):return stop('cap occluded')
        f.grasp=np.median(f.caps,0)-[0,0,39.]
        return move('over',f.grasp+[0,0,128],grip=-.185)
    if p=='fit_tool_f2_over':
        return move('down',f.grasp,grip=-.185,speed=82)
    if p=='fit_tool_f2_down':
        return move('close',h.xyz,grip=.21,dwell=280)
    if h.load[2]<.1:return stop('thumb lost contact with driver')
    if p=='fit_tool_f2_close':
        return move('test',h.xyz+[0,0,22],grip=.21,speed=42,dwell=115)
    if p=='fit_tool_f2_test':
        return move('lift',h.xyz+[0,0,142],grip=.21)
    seat=f.base+[9.8,21.2,0.]
    if p=='fit_tool_f2_lift':
        return move('cross',seat+[24,-158,242],grip=.21,head=(0,.90))
    if p=='fit_tool_f2_cross':
        return move('hover',seat+[0,-4,255],[.193,-.045,0],grip=.21,head=(0,.90))
    if p=='fit_tool_f2_hover':
        return move('approach',seat+[-14.3,-3.4,168],[.19,-.078,0],grip=.21,prod=[-.245,-.235,-.245,0.],speed=62,head=(0,.90))
    wrist=[.19,-.078,0.]
    if p=='fit_tool_f2_approach':
        return move('align',seat+[-10.35,-1.41,160],wrist,grip=.21,speed=15,head=(0,.90))
    if p=='fit_tool_f2_align':
        return move('hold_outer',f.base+[-116.,176.,34.],[0,0,.65],-.15,117,110,(0,.90),'left')
    if b.stage=='tight2':
        if p=='fit_tool_f2_hold_left':
            return move('hold_probe',seat+[-9.55,-.3,157.1],wrist,.21,12,135,(0,.9))
        if p=='fit_tool_f2_hold_probe':
            return move('hold_back',seat+[-9.55,-.3,156.05],wrist,.21,5,540,(0,.9),power=-4.)
        if p=='fit_tool_f2_hold_back':
            return move('hold_zero',h.xyz,logrot(h.R),.21,6,170,(0,.9))
        if p=='fit_tool_f2_hold_zero':return move('hold_forward',h.xyz+[.52,-.2,-2.57],logrot(h.R),.21,5,2310,(0,.9),power=10.)
        if p=='fit_tool_f2_hold_forward':return move('hold_stop0',h.xyz,logrot(h.R),.21,7,320,(0,.9))
        if p=='fit_tool_f2_hold_stop0':
            return move('hold_rise',h.xyz+[-6.,-2.,41.],logrot(h.R),.21,45,180,(0,.9))
        if p=='fit_tool_f2_hold_rise':
            return move('hold_around',h.xyz+[-5.,0.,103.],logrot(h.R),.21,106,110,(0,.9))
    prod=[-.245,-.055,-.245,0.]
    second=f.base+[48.8,49.2,0.]
    if p=='fit_tool_f2_hold_around' or p.startswith('fit_tool_f2_hold_ease'):
        b.stage='tight3'
        step=1 if p=='fit_tool_f2_hold_around' else int(p.split('ease')[-1])+1
        if step<=6:
            prod[1]=-.235+.03*step
            return move('hold_ease'+str(step),h.xyz,logrot(h.R),.21,25,155,(0,.90),prod=prod)
        return move('hold_pre',second+[11.,-3.,292],[.19,.069,0],.21,105,125,(0,.90),prod=prod)
    if p=='fit_tool_f2_hold_pre':
        return move('hold_up',second+[14.,-3.,185],[.19,.069,0],.21,87,145,(0,.90),prod=prod)
    wrist=[.19,.069,0.]
    if p=='fit_tool_f2_hold_up':
        return move('hold_down',second+[12.92,-2.94,157.82],wrist,.21,23,165,(0,.9),prod=prod)
    if p=='fit_tool_f2_hold_down':
        return move('hold_reverse',second+[12.92,-2.94,156.54],wrist,.21,5,860,(0,.90),power=-4.,prod=prod)
    if p=='fit_tool_f2_hold_reverse':
        return move('hold_stop',h.xyz,logrot(h.R),.21,6,175,(0,.90),prod=prod)
    if p=='fit_tool_f2_hold_stop':
        return move('hold_center',h.xyz+[-.68,.51,.02],logrot(h.R),.21,5,240,(0,.9),prod=prod)
    if p=='fit_tool_f2_hold_center':
        return move('hold_drive',h.xyz+[.08,.04,-2.34],logrot(h.R),.21,5,2320,(0,.9),power=10.,prod=prod)
    if p=='fit_tool_f2_hold_outer':
        return move('hold_curl',f.base+[-102.,98.,33.],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,94,115,(0,.90),'left',prod=prod)
    if p=='fit_tool_f2_hold_curl':
        return move('hold_left',f.base+[-102.,90.,24.1],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,84,175,(0,.90),'left',prod=prod)
    if p=='fit_tool_f2_hold_drive':
        return move('hold_halt',h.xyz,logrot(h.R),.21,6,1500,(0,.9),prod=prod)
    if p=='fit_tool_f2_hold_halt':
        return move('hold_free',h.xyz+[5.,3.,94.],logrot(h.R),.21,76,110,(0,.90),prod=prod)
    if p=='fit_tool_f2_hold_free':
        return move('hold_reach',l.xyz+[-64.,115.,110.],logrot(l.R),-.15,138,160,(0,.9),'left',prod=prod)
    if p=='fit_tool_f2_hold_reach':
        return move('hold_clear',h.xyz+[-2,0,52],logrot(h.R),.21,105,155,(0,.9),prod=[-.245,-.026,-.245,0.])
    if p=='fit_tool_f2_hold_clear':return move('hold_gate',f.base+[31,-146,273],[.208,-.004,0],.21,153,125,(0,.9),prod=[-.245,0.,-.245,0.])
    prod=[-.245,0.,-.245,0.]
    if p=='fit_tool_f2_hold_gate':
        return move('hold_tray',[458,-335,1130],[.208,-.004,0],.21,157,110,(-.43,.95),prod=prod)
    if p=='fit_tool_f2_hold_tray':
        return move('stow_park',[425,-550,1062],[.208,-.004,0],.21,154,110,(-.51,.97),prod=prod)
    if p=='fit_tool_f2_stow_park':
        return move('stow_base',[425,-550,931],[.208,-.004,0],.21,75,155,(-.51,.97),prod=prod)
    if p in ('fit_tool_f2_stow_base','fit_tool_f2_stow_rackfit'):
        return move('stow_letgo',h.xyz,logrot(h.R),-.17,37,280,(-.51,.97),prod=prod)
    return stop('review driver posture')
