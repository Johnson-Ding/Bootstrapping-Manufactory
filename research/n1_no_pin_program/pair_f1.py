"""F1 fasteners. Keep the unlatched flange supported by gravity during tool pickup."""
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
    def move(n,x,rot=(0,0,0),grip=-.17,speed=149,dwell=105,head=(-.51,.96),side='right',power=0.,prod=(-.245,0.,-.245,0.)):
        return b.move(o,'fit_tool_f1_'+n,x,side=side,rot=rot,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'power':[power],'product':list(prod)},watch='')
    if status=='timeout' and p=='fit_tool_f1_hold_halt':return move('hold_halt',h.xyz,logrot(h.R),.21,8,270,(0,.90),prod=[.3,0.,-.245,0.])
    if p=='fit_tool_f1_hold_letgo':return move('hold_rest',h.xyz+[0,0,139],logrot(h.R),-.17,127,175,(-.51,.97),prod=[0,0,0,0])
    if status=='timeout' and p=='fit_tool_f1_hold_settle':return move('hold_settle',h.xyz,logrot(h.R),.21,6,420,(0,.9))
    if status=='timeout' and p=='fit_tool_f1_hold_base' and h.xyz[2]>933.:return move('hold_rackfit',[422,-544,931],[.196,-.066,0],.21,17,185,(-.51,.97),prod=[0,0,0,0])
    if status!='achieved' and p!='fit_tool_f1_hold_brace':return stop(p+' '+status)
    if p=='fit_fast_check':
        b.stage='tight0'
        return move('clear',l.xyz+[-67,124,138],[0,-.28,.83],side='left',head=(0.,.86))
    if 'tool_cap' in o.points:
        f.caps=getattr(f,'caps',[])+[o.points['tool_cap']]
    if p=='fit_tool_f1_clear':
        return move('scan',[345,-296,1135],[0,-.55,0],head=(-.51,.87),dwell=385)
    if p=='fit_tool_f1_scan':
        return move('inspect',h.xyz,logrot(h.R),head=(-.5,1.02),dwell=320)
    if p=='fit_tool_f1_inspect':
        if not getattr(f,'caps',[]):return stop('cap occluded')
        f.grasp=np.median(f.caps,0)-[0,0,39.]
        return move('over',f.grasp+[0,0,128],grip=-.185)
    if p=='fit_tool_f1_over':
        return move('down',f.grasp,grip=-.185,speed=82)
    if p=='fit_tool_f1_down':
        return move('close',h.xyz,grip=.21,dwell=280)
    if h.load[2]<.1:return stop('thumb lost contact with driver')
    if p=='fit_tool_f1_close':
        return move('test',h.xyz+[0,0,22],grip=.21,speed=42,dwell=115)
    if p=='fit_tool_f1_test':
        return move('lift',h.xyz+[0,0,142],grip=.21)
    seat=f.base+[-47.5,22.,0.]
    if p=='fit_tool_f1_lift':
        return move('cross',seat+[24,-158,242],grip=.21,head=(0,.90))
    if p=='fit_tool_f1_cross':
        return move('hover',seat+[0,-4,223],[.193,-.045,0],grip=.21,head=(0,.90))
    if p=='fit_tool_f1_hover':
        return move('approach',seat+[-.6,-2.9,166],[.193,-.045,0],grip=.21,speed=62,head=(0,.90))
    wrist=[.162,-.305,0.]
    if p=='fit_tool_f1_approach':
        return move('align',seat+[-14.48,.11,171],wrist,grip=.21,speed=62,head=(0,.90))
    if p=='fit_tool_f1_align':
        return move('probe',seat+[-14.48,.11,157.8],wrist,grip=.21,speed=22,head=(0,.90))
    if p=='fit_tool_f1_probe':
        return move('back',seat+[-14.48,.11,156.85],wrist,.21,5,515,(0,.9),power=-4.)
    if p=='fit_tool_f1_back':
        return move('off',h.xyz,logrot(h.R),.21,7,165,(0,.9))
    if p in ('fit_tool_f1_off','fit_tool_f1_hold_brace') and l.xyz[1]>120:
        return move('hold_out',f.base+[32,212,73],[0,0,0],-.15,134,80,(0,.90),'left')
    if p=='fit_tool_f1_hold_out':
        return move('hold_brace',f.base+[23,116,27],[0,0,0],-.15,110,230,(0,.90),'left')
    if p=='fit_tool_f1_hold_brace':
        return move('hold_correct',seat+[-13.9,-1.35,157.4],[.155,-.298,0],.21,6,190,(0,.90))
    if p=='fit_tool_f1_hold_correct':
        return move('hold_back',h.xyz+[0,0,-.45],logrot(h.R),.21,5,540,(0,.9),power=-3.)
    if p=='fit_tool_f1_hold_back':
        return move('hold_off',h.xyz,logrot(h.R),.21,6,180,(0,.9))
    if p=='fit_tool_f1_hold_off':
        return move('hold_forward',h.xyz+[1.98,-.68,-2.29],[.153,-.283,0],.21,5,2150,(0,.9),power=10.)
    if p=="fit_tool_f1_hold_forward":
        return move('hold_settle',h.xyz,logrot(h.R),.21,8,175,(0,.9))
    if p=='fit_tool_f1_hold_settle':
        return move('hold_retreat',h.xyz+[-7.,-4.,71.],logrot(h.R),.21,68,135,(0,.92))
    if p=='fit_tool_f1_hold_retreat':
        return move('hold_unload',l.xyz+[5.,113.,93.],logrot(l.R),-.15,115,150,(0,.92),'left')
    if p=='fit_tool_f1_hold_unload':
        return move('hold_around',h.xyz+[-44.,-115.,85.],logrot(h.R),.21,148,90,(0,.92))
    prod=[.30,0.,-.245,0.]
    if p=='fit_tool_f1_hold_around':
        b.stage='tight1'
        return move('hold_move',f.base+[-119.,218.,97.],[0,0,.54],-.15,136,120,(0,.90),'left',prod=prod)
    second=f.base+[-8.5,50.,0.]
    if p=='fit_tool_f1_hold_move':
        return move('hold_pre',second+[7.,-7.,295],[.16,-.18,0],.21,135,140,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_pre':
        return move('hold_up',second+[9.,-3.,193],[.16,-.18,0],.21,100,145,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_up':
        return move('hold_probe',second+[9.,-3.,171],[.16,-.18,0],.21,37,130,(0,.90),prod=prod)
    wrist=[.202,-.104,0.]
    if p=='fit_tool_f1_hold_probe':
        return move('hold_down',second+[7.8,-2.45,160.],wrist,.21,23,165,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_down':
        return move('hold_reverse',second+[7.8,-2.45,158.45],wrist,.21,5,515,(0,.90),power=-4.,prod=prod)
    if p=='fit_tool_f1_hold_reverse':
        return move('hold_stop',h.xyz,logrot(h.R),.21,6,175,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_stop':
        return move('hold_outer',f.base+[-116.,176.,34.],[0,0,.65],-.15,117,110,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_outer':
        return move('hold_curl',f.base+[-102.,98.,33.],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,94,115,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_curl':
        return move('hold_left',f.base+[-102.,90.,24.1],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,84,175,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_left':
        return move('hold_seek',h.xyz+[-.68,-.15,-1.25],logrot(h.R),.21,6,515,(0,.90),power=-3.,prod=prod)
    if p=='fit_tool_f1_hold_seek':
        return move('hold_pause',h.xyz,logrot(h.R),.21,7,250,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_pause':
        return move('hold_find',h.xyz+[-.02,-.22,-2.12],[.202,-.093,0],.21,6,910,(0,.90),power=4.,prod=prod)
    if p=='fit_tool_f1_hold_find':
        return move('hold_zero',h.xyz,logrot(h.R),.21,6,1420,(0,.90),power=-5.,prod=prod)
    if p=='fit_tool_f1_hold_zero':
        return move('hold_brake',h.xyz,logrot(h.R),.21,6,320,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_brake':
        return move('hold_drive',h.xyz+[.22,.25,-2.55],logrot(h.R),.21,5,2350,(0,.90),power=10.,prod=prod)
    if p=='fit_tool_f1_hold_drive':
        return move('hold_halt',h.xyz,logrot(h.R),.21,6,1500,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_halt':
        return move('hold_free',h.xyz+[5.,3.,94.],logrot(h.R),.21,76,110,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_free':
        return move('hold_reach',l.xyz+[-64.,115.,110.],logrot(l.R),-.15,138,160,(0,.9),'left',prod=prod)
    if p=='fit_tool_f1_hold_reach':
        return move('hold_gate',f.base+[31,-146,273],logrot(h.R),.21,158,125,(0,.9),prod=prod)
    prod=[0.,0.,0.,0.]
    if p=='fit_tool_f1_hold_gate':
        return move('hold_tray',[458,-335,1130],[.20,-.144,0],.21,157,110,(-.43,.95),prod=prod)
    if p=='fit_tool_f1_hold_tray':
        return move('hold_park',[421,-545,1062],[.20,-.144,0],.21,154,110,(-.51,.97),prod=prod)
    if p=='fit_tool_f1_hold_park':
        return move('hold_base',[421,-545,931],[.20,-.144,0],.21,75,155,(-.51,.97),prod=prod)
    if p in ('fit_tool_f1_hold_base','fit_tool_f1_hold_rackfit'):
        return move('hold_letgo',h.xyz,logrot(h.R),-.17,37,280,(-.51,.97),prod=prod)
    return stop('review driver posture')
