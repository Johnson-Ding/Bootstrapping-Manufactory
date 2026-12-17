"""F2 tray handling using a side grasp and the lower flange as gravity support."""
import numpy as np
from goal_harness import rotation,logrot,norm
from runtime import Request

def stack(f,b,o,status):
    p=b.phase
    h=o.hands['left']
    def move(s,x,r,grip=-.16,speed=146,dwell=110,head=(.51,.94)):
        a=b.move(o,'fit_stack_'+s,x,side='left',rot=r,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'opposition':[.05,0.]},watch='')
        return a
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    if p=='fit_tool_f1_hold_rest':
        b.stage='f2'
        return move('out',[246,138,1060],[0,-.47,0])
    if p=='fit_stack_enter' and status=='timeout':
        options=[dict(method='back straight up to survey the shell',dz=142,speed=99),dict(method='unload slowly along approach normal then check forces',dz=70,speed=52)]
        j=b.select(o,dict(task='Recover from failed overhead descent. Review timestamped System 0 effort, convergence and load trends before choosing distance. Avoid disturbing the stack or rotating while in contact.',outcome=status),options)
        option=options[j]
        a=move('unload',h.xyz+[0,0,option['dz']],logrot(h.R),-.178,option['speed'],200)
        a.goal.aux['opposition']=[-.1268,0.]
        return a
    if p=='fit_stack_unload' and status=='achieved':
        a=move('withdraw',h.xyz+[0,0,63],logrot(h.R),-.178,115,180)
        a.goal.aux['opposition']=[-.1268,0.]
        return a
    if p=='fit_stack_flip' and status=='timeout' and not hasattr(f,'flip_retry'):
        f.flip_retry=True
        return move('flip',h.xyz,[0,0,-3.14],0.,87,215)
    if status!='achieved' and p not in ('fit_stack_pad_contact','fit_stack_pad_held_roll','fit_stack_pad_pair_upright','fit_stack_pad_pair_parkup') and not (p=='fit_stack_close' and min(h.load[0],h.load[2])>.2):return stop('tray '+p+' '+status)
    if p=='fit_stack_out':
        return move('gate',[252,389,1038],[0,-.8,0])
    if p=='fit_stack_gate':
        return move('scan',[244,550,1100],[0,-1.2,0],head=(.51,.87),dwell=355)
    if p=='fit_stack_scan':
        return move('view',h.xyz,logrot(h.R),head=(.51,1.07),dwell=315)
    if p=='fit_stack_view':
        return move('inspect',h.xyz,logrot(h.R),head=(.49,.93),dwell=285)
    if p=='fit_stack_inspect':
        shoe=o.points.get('tray_shoe',np.empty((0,3)))
        shell=o.points.get('tray_ivory',np.empty((0,3)))
        shoe=shoe[(shoe[:,1]<530)&(abs(shoe[:,2]-790)<.6)]
        if len(shoe)<5 or len(shell)<3:return stop('shoe obscured')
        f.foot=np.array([np.min(shoe[:,0])+22.5,np.max(shoe[:,1])-18.8,np.median(shoe[:,2])-5.])
        print('shoe',f.foot)
        f.g=f.foot+[.0,0.,25.15]
        f.R=[-.023,-.024,0]
    def hold(n,x,grip,speed=125,dwell=110):
        a=move(n,x,f.R,grip[0],speed,dwell)
        a.goal.grip[:]=grip
        a.goal.aux['opposition']=[-.1268,0.]
        return a
    f.pre=[-.18,-.18,-.246]
    f.pinch=[-0.018,-0.025,-0.112]
    if p=='fit_stack_withdraw':
        f.foot=np.asarray(f.last_target)+[.5,5.,-200.]
        f.g=f.foot+[14.,1.,35.]
        f.R=[0.,-.025,0.]
    def upper(n,x,grip,speed=105,dwell=135):
        a=move(n,x,f.R,grip[0],speed,dwell)
        a.goal.grip[:]=grip
        a.goal.aux['opposition']=[.0,0.]
        return a
    f.pre=[-.206,-.18,-.214]
    f.pinch=[-.043,-.18,-.032]
    if p=='fit_stack_withdraw':
        return upper('above',f.g+[0,0,43],f.pre,99)
    if p=='fit_stack_above':
        return upper('down',f.g,f.pre,55)
    if p=='fit_stack_down':
        return upper('pinch',h.xyz,f.pinch,28,265)
    if p=='fit_stack_pinch' and min(h.load[0],h.load[2])>.2:
        return upper('probe',h.xyz+[0,0,12],f.pinch,28,165)
    if p in ('fit_stack_probe','fit_stack_isolate','fit_stack_stand'):
        if min(h.load[0],h.load[2])<.25:return stop('module lost')
        if p=='fit_stack_probe':
            f.R=logrot(rotation([.052,.080,.009])@h.R)
            return upper('isolate',[448.,470.,831.],f.pinch,150,40)
        if p=='fit_stack_isolate':
            return upper('stand',[448.,470.,810.2],f.pinch,55,95)
        return upper('drop',h.xyz,f.pre,22,250)
    if p=='fit_stack_drop':return upper('recheck',h.xyz+[0,0,165],f.pre,117,230)
    spread=[-.18,-.18,-.18]
    squeeze=[-.06,-.06,-.01]
    def plate(n,x,u,speed=110,dwell=110):
        a=move(n,x,f.R,u[0],speed,dwell)
        a.goal.grip[:]=u
        a.goal.aux['opposition']=[0.,0.]
        return a
    if p=='fit_stack_recheck':
        v=o.points.get('tray_shoe',np.empty((0,3)))
        v=v[(v[:,0]>480)&(v[:,1]<530)&(abs(v[:,2]-790)<3)]
        if len(v)<6:return stop('need fresh flange edges')
        f.foot=np.array([np.min(v[:,0])+24,np.max(v[:,1])-19.5,np.median(v[:,2])-5])
        f.R=[0.,-.025,0.]
        return plate('poise',f.foot+[0,0,74],spread)
    if p=='fit_stack_poise':return plate('lower',f.foot+[0,0,24.25],spread,60)
    if p=='fit_stack_lower':return plate('close',h.xyz,squeeze,28,170)
    if p=='fit_stack_close' and min(h.load)>.1:return plate('test',h.xyz+[0,0,16],squeeze,37,140)
    route={
        'test':('rise',[531,457,993]),
        'rise':('in',[234,452,993]),
        'in':('pass',[234,123,994]),
    }
    if p[10:] in route and min(h.load)>.1:
        name,target=route[p[10:]]
        return plate(name,target,squeeze,152,85)
    seat=f.base+[29.,32.9,0.]
    def dock(s,x,u=squeeze,speed=135,dwell=140):
        f.R=[.036,-.025,0.]
        a=plate(s,x,u,speed,dwell)
        a.goal.aux.update(head=[0.,.94],product=[-.245,0.,-.245,0.])
        return a
    if p=='fit_stack_pass':return dock('carry_above',seat+[0,0,184.])
    if p=='fit_stack_carry_above':return dock('carry_high',seat+[0,0,55.],speed=87)
    if p=='fit_stack_carry_high':return dock('carry_low',seat+[0,0,30.5],speed=34)
    ease=[-.183,-.183,-.25]
    if p=='fit_stack_carry_low':return dock('carry_trim',h.xyz+[-.3,-.78,-.4],speed=8,dwell=210)
    if p=='fit_stack_carry_trim':return dock('carry_easy',h.xyz,[-.089,-.089,-.15],speed=6,dwell=70)
    if p=='fit_stack_carry_easy':return dock('release',h.xyz,ease,15,305)
    if p=='fit_stack_release':return dock('away',h.xyz+[0,0,155],ease,114,230)
    if p=='fit_stack_away':
        return move('rim',[234,133,1045],[0,-.30,0])
    if p=='fit_stack_rim':
        return move('rescan',[231,457,1003],[0,-.58,0],head=(.49,.93),dwell=260)
    if p=='fit_stack_rescan':
        v=o.points.get('tray_dark',np.empty((0,3)))
        v=v[(v[:,0]>380)&(v[:,0]<480)&(v[:,1]>435)&(v[:,1]<500)&(v[:,2]<813)]
        if len(v)<8:return stop('no casing')
        f.case=np.array([np.min(v[:,0])+13,np.min(v[:,1])+17.,775.])
        f.g=f.case+[14.,-.2,42.3]
        f.R=[0.,.008,.01]
        return upper('back',f.g+[0,0,75],f.pre,135)
    if p=='fit_stack_back':return upper('below',f.g,f.pre,64)
    if p=='fit_stack_below':return upper('grasp',h.xyz,f.pinch,18,180)
    if p=='fit_stack_grasp' and min(h.load[0],h.load[2])>.25:
        return upper('grasp_rise',h.xyz+[0,0,146],f.pinch,136,290)
    convoy={
        'grasp_rise':('grasp_west',[230,468,970],.0,.01),
        'grasp_west':('grasp_gate',[230,306,990],.0,.01),
        'grasp_gate':('grasp_south',[230,132,1007],.0,.01),
    }
    if p[10:] in convoy and min(h.load[0],h.load[2])>.15:
        name,x,rx,ry=convoy[p[10:]]
        f.R=[rx,ry,.01]
        return upper(name,x,f.pinch,154,70)
    def reunite(s,d,rot,speed,dwell=130):
        f.R=rot
        a=upper('grasp_'+s,f.base+d,f.pinch,speed,dwell)
        a.goal.aux.update(head=[0.,.94],product=[-.245,0.,-.245,0.])
        return a
    if p=='fit_stack_grasp_south':
        return reunite('front',[43.,41.,182.],[-.004,-.055,.245],151)
    if p=='fit_stack_grasp_front' and min(h.load[0],h.load[2])>.25:
        return reunite('hover',[42.9,40.2,67.],[-.008,-.064,.285],92)
    if p=='fit_stack_grasp_hover':
        return reunite('land',[39.6,39.4,46.7],[-.008,-.064,.275],24,170)
    if p=='fit_stack_grasp_land':
        a=reunite('open',h.xyz-f.base,f.R,12,250)
        a.goal.grip[:]=[-.15,-.18,-.15]
        return a
    if p=='fit_stack_grasp_open':
        a=reunite('back',h.xyz-f.base+[0,0,142],f.R,100,250)
        a.goal.grip[:]=[-.15,-.18,-.15]
        return a
    if p=='fit_stack_grasp_back' and getattr(b,'program_mode',False):
        if 'f2' not in b.evidence or 'link' not in b.evidence:
            return stop('unconfirmed F2 release')
        b.stage='seat2'
        f.seen=[]
        f.scan=0
        f.second=True
        f.caps=[]
        return b.move(o,'fit_fast_escape',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],
                      grip=-.16,speed=145,dwell=110,aux={'head':[.5,.91]},watch='')
    if p.startswith('fit_stack_pad') or p=='fit_stack_grasp_back':
        from pad_transfer import transfer
        return transfer(f,b,o,status)
    return stop('inspect module transfer')
