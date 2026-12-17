"""Adapted from n1_no_pin_next l17 for the pin-bearing hand. F1 fasteners. Keep the unlatched flange supported by gravity during tool pickup."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def run(f,b,o,status):
    p=b.phase
    if getattr(f,'final_plate',False) and (p=='fit_tool_f1_lift' or p.startswith('fit_tool_f1_hold_final_')):
        from f2_service import drive
        return drive(f,b,o,status)
    h=o.hands['right']
    l=o.hands['left']
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    def move(n,x,rot=(0,0,0),grip=-.17,speed=149,dwell=105,head=(-.51,.96),side='right',power=0.,prod=(-.245,0.,-.245,0.)):
        return b.move(o,'fit_tool_f1_'+n,x,side=side,rot=rot,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'power':[power],'product':list(prod)},watch='')
    if status=='timeout' and p=='fit_tool_f1_hold_settle':return move('hold_settle',h.xyz,logrot(h.R),.21,6,420,(0,.9))
    observed=getattr(f,'final_plate',False) and p in ('fit_tool_f1_scan','fit_tool_f1_inspect') and status=='timeout' and 'tool_cap' in o.points and norm(h.xyz-[345,-296,1135])<4
    if getattr(f,'final_plate',False) and 'fixture_rim' in o.points:
        view=o.points['fixture_rim']
        if norm(view[:3]-f.flange)<10:f.flange,f.palm_yaw=view[:3],view[3]
    if not observed and status!='achieved' and p not in ('fit_tool_f1_hold_brace','fit_tool_f1_hold_base'):return stop(p+' '+status)
    if p=='fit_fast_check':
        f.heads=o.points.get('crown',[])
        f.caps=[]
        if getattr(f,'final_plate',False):
            b.stage='tight2'
            return move('clear',l.xyz+[4,145,164],[0,-.28,.83],side='left',head=(0.,.86))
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
        f.reverse=b.select(o,dict(task='Choose probing duration for flange fasteners. Reverse lightly to align, then brace palm. Assess wrist tracking and previous slip.',caps=f.caps,base=f.base,crowns=getattr(f,'heads',[]),right=h.xyz,left=l.xyz),[dict(method='short reverse for upright clearance'),dict(method='extend reverse if axis uncertain')]) if b.select else 0
        f.grasp=np.median(f.caps,0)-[0,0,39.]
        return move('over',f.grasp+[0,0,128],grip=-.185)
    if p=='fit_tool_f1_over':
        return move('down',f.grasp,grip=-.185,speed=82)
    if p=='fit_tool_f1_down':
        return move('close',h.xyz,grip=.21,dwell=280)
    if p=='fit_tool_f1_hold_letgo':
        return move('hold_rest',h.xyz+[0,0,130],logrot(h.R),-.17,102,225,(-.51,.95))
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
    if p in ('fit_tool_f1_hover','fit_tool_f1_approach','fit_tool_f1_align','fit_tool_f1_probe','fit_tool_f1_back'):
        print('shaft',o.points.get('shaft'),h.xyz,h.load)
    if p=='fit_tool_f1_hover':
        return move('approach',seat+[-9.76,-.64,183],[.174,.012,0.],grip=.21,speed=62,head=(0,.90))
    wrist=[.174,.012,0.]
    if p=='fit_tool_f1_approach':
        return move('align',seat+[-9.76,-.64,171],wrist,grip=.21,speed=62,head=(0,.90))
    if p=='fit_tool_f1_align':
        return move('probe',seat+[-9.76,-.64,157.8],wrist,grip=.21,speed=22,head=(0,.90))
    if p=='fit_tool_f1_probe':
        return move('back',seat+[-9.76,-.64,156.85],wrist,.21,5,515+170*f.reverse,(0,.9),power=-4.)
    if p=='fit_tool_f1_back':
        return move('off',h.xyz,logrot(h.R),.21,7,165,(0,.9))
    if p=='fit_tool_f1_off':
        return move('hold_out',f.base+[32,212,73],[0,0,0],-.15,134,80,(0,.90),'left')
    if p=='fit_tool_f1_hold_out':
        return move('hold_brace',f.base+[21,116,27],[0,0,0],-.15,110,230,(0,.90),'left')
    if p=='fit_tool_f1_hold_brace' and l.xyz[1]>120:return stop('brace inaccessible')
    if p=='fit_tool_f1_hold_brace':
        return move('hold_ease',h.xyz+[0.,0.,3.25],logrot(h.R),.21,9,80,(0,.90))
    if p=='fit_tool_f1_hold_ease':
        return move('hold_correct',seat+[-7.21,-2.21,158.16],[.174,.012,0],.21,8,130,(0,.90))
    if p=='fit_tool_f1_hold_correct':
        return move('hold_back',h.xyz+[.21,.16,-2.82],logrot(h.R),.21,5,705,(0,.9),power=-2.6)
    if p=='fit_tool_f1_hold_back':
        return move('hold_forward',h.xyz+[.12,.16,-1.93],logrot(h.R),.21,5,5700,(0,.9),power=8.)
    if p=='fit_tool_f1_hold_off':
        return move('hold_forward',h.xyz+[.05,.11,-2.78],[.174,.012,0],.21,5,3250,(0,.9),power=10.)
    if p=="fit_tool_f1_hold_forward":
        return move('hold_settle',h.xyz,logrot(h.R),.21,8,175,(0,.9))
    if p=='fit_tool_f1_hold_settle':
        f.reseat=h.xyz.copy()
        f.r=logrot(h.R)
        return move('hold_reset',f.reseat+[.0,.0,-.46],f.r,.21,5,6350,(0,.90),power=-7.)
    if p=='fit_tool_f1_hold_reset':
        return move('hold_center',h.xyz,logrot(h.R),.21,5,280,(0,.90))
    if p=='fit_tool_f1_hold_center':
        return move('hold_finish',f.reseat+[1.65,-.1,-1.26],f.r+[.002,.011,0.],.21,5,6400,(0,.90),power=8.)
    if p=='fit_tool_f1_hold_finish':
        return move('hold_done',h.xyz,logrot(h.R),.21,6,230,(0,.90))
    if p=='fit_tool_f1_hold_done':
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
        return move('hold_top',second+[-68.,-83.,305],logrot(h.R),.21,125,110,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_top':
        return move('hold_pre',second+[2.,-8.,293],[.17,-.063,0],.21,120,140,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_pre':
        return move('hold_up',second+[10.,-4.,193],[.19,.07,0],.21,100,145,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_up':
        return move('hold_probe',second+[13.,-.65,171],[.191,.119,0],.21,37,130,(0,.90),prod=prod)
    wrist=[.19,.101,0.]
    if p=='fit_tool_f1_hold_probe':
        return move('hold_down',second+[11.3,1.3,165.],wrist,.21,23,165,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_release':
        return move('hold_reverse',second+[13.,-.9,158.45],wrist,.21,5,515,(0,.90),power=-4.,prod=prod)
    if p=='fit_tool_f1_hold_reverse':
        return move('hold_stop',h.xyz,logrot(h.R),.21,6,175,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_down':
        return move('hold_outer',f.base+[-116.,176.,34.],[0,0,.65],-.15,117,110,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_outer':
        return move('hold_curl',f.base+[-102.,98.,33.],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,94,115,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_curl':
        return move('hold_left',f.base+[-102.,90.,24.1],logrot(rotation([0,-.08,0])@rotation([0,0,.65])),-.15,84,175,(0,.90),'left',prod=prod)
    if p=='fit_tool_f1_hold_left':
        if not hasattr(f,'seek'):f.seek=b.select(o,dict(task='Check next F1 hole. Assess contact and choose reverse probing speed to seat the blade before torque.',posture=h.xyz,hand=h.load,brace=l.xyz,shaft=o.points.get('shaft')), [dict(rpm_rad_s=-2.6),dict(rpm_rad_s=-3.5)]) if b.select else 0
        return move('hold_seek',second+[12.,.38,159.6],wrist,.21,16,190,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_seek':
        return move('hold_zero',second+[12.44,.57,157.3],wrist,.21,5,1680,(0,.90),power=-3.5 if f.seek else -2.6,prod=prod)
    if p=='fit_tool_f1_hold_zero':
        return move('hold_drive',second+[12.8,.67,155.23],wrist,.21,5,5250,(0,.90),power=9.,prod=prod)
    if p=='fit_tool_f1_hold_drive':
        return move('hold_halt',h.xyz,logrot(h.R),.21,6,750,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_halt':
        return move('hold_free',h.xyz+[5.,3.,94.],logrot(h.R),.21,76,110,(0,.90),prod=prod)
    if p=='fit_tool_f1_hold_free':
        return move('hold_reach',l.xyz+[-64.,115.,110.],logrot(l.R),-.15,138,160,(0,.9),'left',prod=prod)
    if p=='fit_tool_f1_hold_reach':
        return move('hold_gate',f.base+[31,-146,273],logrot(h.R),.21,158,125,(0,.9),prod=prod)
    if p=='fit_tool_f1_hold_gate':
        return move('hold_tray',f.grasp+[36,206,203],[.20,.059,0],.21,157,110,(-.43,.95))
    if p=='fit_tool_f1_hold_tray':
        return move('hold_park',f.grasp+[1,-3,135],[.20,.059,0],.21,154,110,(-.51,.97))
    if p=='fit_tool_f1_hold_park':
        return move('hold_base',f.grasp+[3,-3,10],[.20,.059,0],.21,75,155,(-.51,.97))
    if p=='fit_tool_f1_hold_base':
        return move('hold_letgo',h.xyz,logrot(h.R),-.17,37,280,(-.51,.97))
    return stop('review driver posture')
