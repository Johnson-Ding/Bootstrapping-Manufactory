"""Recover the parked tactile pad from its head-camera depth samples."""
import numpy as np
from goal_harness import rotation,logrot
from runtime import Request
def transfer(f,b,o,status):
    p=b.phase
    h=o.hands['left']
    def move(n,x,r=None,grip=-.16,speed=151,dwell=150,head=(.51,.94),pinch=False):
        a=b.move(o,'fit_stack_pad_'+n,x,side='left',rot=f.R if r is None else r,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'opposition':[.05,0.],'product':[-.245,0.,-.245,0.]},watch='')
        if pinch:a.goal.grip[:]=[grip,.313,grip+.005]
        return a
    if p=='fit_stack_grasp_back':return move('rim',[230,133,1063],[0,-.29,.12])
    if p=='fit_stack_pad_rim':return move('cross',[230,456,1035],[0,-.64,0.],dwell=315)
    if p=='fit_stack_pad_cross' and 'pad_face' in o.points:
        f.R=logrot(rotation([0,0,1.035])@rotation([0.,-.012,0.]))
        f.g=o.points['pad_face']+[2.,-.5,0]+rotation(f.R)@[14.,.7,21.65]
        return move('over',f.g+[0,0,113],grip=-.12,pinch=True)
    if p=='fit_stack_pad_over' and not hasattr(f,'g'):
        center=np.asarray(f.last_target)-[0,0,113]-rotation(f.R)@[14.,.7,21.65]
        f.R=logrot(rotation([0,0,1.035])@rotation([0.,-.012,0.]))
        f.g=center+rotation(f.R)@[16.,-.85,21.65]
    if p=='fit_stack_pad_over':return move('lower',f.g+[0,0,6],grip=-.1,speed=56,pinch=True)
    if p=='fit_stack_pad_lower':return move('contact',f.g,grip=-.073,speed=23,pinch=True)
    if p=='fit_stack_pad_contact':return move('held',h.xyz-[0,0,.1],grip=-.033,speed=26,dwell=200,pinch=True)
    if p=='fit_stack_pad_held':return move('held_probe',h.xyz+[0,0,15],grip=-.033,speed=25,dwell=170,pinch=True)
    if p=='fit_stack_pad_held_probe' and min(h.load[0],h.load[2])>.1:
        return move('held_lift',h.xyz+[0,0,151],grip=-.033,speed=112,dwell=145,pinch=True)
    if p.startswith('fit_stack_pad_held_') and min(h.load[0],h.load[2])<.05:
        b.reason='pad contact lost'
        return Request('blocked',b.reason,(p,status))
    if p=='fit_stack_pad_held_lift':return move('held_west',[238,445,1020],[0,0,0.],grip=-.033,pinch=True)
    if p=='fit_stack_pad_held_west':return move('held_pass',[236,128,1024],[.2,-.08,.69],grip=-.033,pinch=True,head=(0,.91))
    def face(s,x,rx,ry,rz,speed=127):
        r=logrot(rotation([rx,0,0])@rotation([.05,ry,rz]))
        return move('held_'+s,x,r,grip=-.033,speed=speed,pinch=True,head=(0.,.92))
    if p=='fit_stack_pad_held_pass':return face('raise',[375,22,1120],.63,.03,1.28)
    if p=='fit_stack_pad_held_raise':return face('grip',[551,-66,1110],1.19,.04,1.8)
    if p=='fit_stack_pad_held_grip':return face('roll',[635,-32,1083],1.72,.10,2.14,83)
    if p=='fit_stack_pad_held_roll':return face('fore',[635,-48,1023],1.77,.06,2.,85)
    if p=='fit_stack_pad_held_fore':return face('pre',[630,-50,1000],1.79,.03,2.,61)
    def present(name,dr,x,y,z,speed,dwell=130):
        R=rotation([np.radians(108+dr),0,0])@rotation([.042,.292,.32])
        target=f.base+[28.6,-17.33+35.35,99.45]+[x,y,z]-R@[-13.4,.75,-22.65]
        return move('held_'+name,target,logrot(R),grip=-.033,speed=speed,pinch=True,head=(0.,.92),dwell=dwell)
    if p=='fit_stack_pad_held_early':
        a=move('held_shift',h.xyz,logrot(h.R),speed=10,dwell=570,head=(0.,.92))
        a.goal.grip[:]=[-.158,.313,.097]
        return a
    def roll(s,x,r,speed,dwell=165):
        a=move('held_'+s,x,r,speed=speed,dwell=dwell,head=(0.,.92))
        a.goal.grip[:]=[-.194,.313,.133]
        return a
    if p=='fit_stack_pad_held_shift':return roll('tune',[622,-50,994],[1.65,-.056,.56],40,320)
    def align(name,dx,dy,dz,tilt,grip,speed=28,dwell=165):
        R=rotation([np.radians(108+tilt),0,0])@rotation(np.radians([-6.,20.,19.]))
        target=f.base+[28.6,18.0,99.45]+[dx,dy,dz]-R@[-13.44,-8.26,-21.86]
        a=roll(name,target,logrot(R),speed,dwell)
        a.goal.grip[:]=[grip,.313,-.061-grip]
        return a
    if p=='fit_stack_pad_held_edge':return align('tip',-.1,-3.7,-.95,-3.,-.158,46,140)
    if p=='fit_stack_pad_held_tip':return align('touch',-.1,-.25,-.18,-1.8,-.158,13,185)
    def brace(n,x,r,speed=136,dwell=145):
        a=b.move(o,'fit_stack_pad_pair_'+n,x,side='right',rot=r,grip=-.17,speed=speed,dwell=dwell,aux={'head':[0.,.92],'opposition':[.05,0.],'product':[-.245,0.,-.245,0.]},watch='')
        a.goal.grip[0]=.25
        if n in ('overback','outback','safe'):a.goal.aux['opposition']=[.645,0.]
        return a
    if p=='fit_stack_pad_held_pre':return brace('around',[385,-110,1142],[0,-.65,0])
    if p=='fit_stack_pad_pair_around':return brace('over',[470,84,1100],[0,-.56,0])
    if p=='fit_stack_pad_pair_over':return brace('ready',[557,79,1015],[0,-.48,0])
    if p=='fit_stack_pad_pair_ready':return brace('near',f.base+[2,103.,93.],[-.17,-.45,-.038],65)
    if p=='fit_stack_pad_pair_near':return brace('behind',f.base+[2,91.7,93.],[-.17,-.45,-.038],28,170)
    def with_brace(a):
        from dataclasses import replace
        b.phase=a.phase.replace('_held_','_pair_')
        b.last_move=replace(a,phase=b.phase)
        return b.last_move
    if p=='fit_stack_pad_pair_behind':return with_brace(present('side',-10.,0.,-5.,0.,41))
    if p=='fit_stack_pad_pair_side':return with_brace(present('edge',-9.,0.,-2.75,-.85,10))
    if p=='fit_stack_pad_pair_edge':return with_brace(align('tip',-.1,-3.7,-.95,-3.,-.158,46,140))
    if p=='fit_stack_pad_pair_tip':return with_brace(align('touch',-.1,-.25,-.18,-1.8,-.158,13,185))
    if p=='fit_stack_pad_pair_touch':return with_brace(align('apply',.24,1.98,.66,-2.52,-.158,6,290))
    if p in ('fit_stack_pad_pair_apply','fit_stack_pad_pair_bend'):
        bend=p.endswith('apply')
        a=with_brace(align('bend' if bend else 'straight',.24,1.98,.66,-2.52,-.158,5,156 if bend else 251))
        a.goal.aux['product']=[-.245,.145 if bend else 0.,-.245,0.]
        return a
    if p=='fit_stack_pad_pair_recover':
        options=[dict(path='Unload pad along normal first, keep brace',mm=3.1,speed=15),dict(path='Shorter normal clearance with lower speed, keep brace',mm=2.65,speed=10)]
        choice=b.select(o,dict(task='After flex and return keep the loose assembly upright. Use servo history and fingertip pressure to choose the initial clearance for withdrawing the unlatched sensor prior to screw placement.',last=status),options)
        step=options[choice]
        a=roll('relieve',h.xyz-rotation([np.radians(108),0,0])@[0,0,-step['mm']],logrot(h.R),step['speed'],85)
        a.goal.grip[:]=[-.158,.313,.097]
        return with_brace(a)
    if p=='fit_stack_pad_pair_relieve':return with_brace(present('loose',-9.,0.,-5.3,.5,41))
    if p=='fit_stack_pad_pair_loose':return with_brace(face('outside',[640,-46,993],1.61,.29,.32,62))
    normal=rotation([np.radians(108),0,0])[:,2]
    def ease(n,d,f1,thumb,speed,dwell):
        a=roll(n,h.xyz+normal*d,logrot(h.R),speed,dwell)
        a.goal.grip[:]=[f1,.313,thumb]
        return with_brace(a)
    if p=='fit_stack_pad_pair_straight':
        return ease('light',.25,-.181,.08,5,160)
    if p=='fit_stack_pad_pair_light':return ease('yield',.15,-.189,.036,5,110)
    if p=='fit_stack_pad_pair_yield':return ease('release',7.,-.248,-.06,105,60)
    if p=='fit_stack_pad_pair_release':return ease('clear',19.,-.248,-.06,117,130)
    if p=='fit_stack_pad_pair_clear':
        r=o.hands['right']
        return brace('unbrace',r.xyz-normal*18,logrot(r.R),42,310)
    if p=='fit_stack_pad_pair_unbrace':
        a=ease('free',0,-.248,-.06,5,2010)
        return a
    if p=='fit_stack_pad_pair_free':
        a=ease('inspect',0.,-.248,-.06,5,325)
        a.goal.aux['product'][1]=.145
        return a
    if p=='fit_stack_pad_pair_inspect':return ease('rest',0.,-.248,-.06,5,540)
    if p=='fit_stack_pad_pair_rest' and h.load[0]>.01:
        a=ease('catch',0.,-.179,.178,8,310)
        a.goal.aux['opposition']=[.645,0.]
        return a
    def keep(n,x,r,speed=117):
        a=with_brace(roll(n,x,r,speed))
        a.goal.grip[:]=[-.179,.313,.178]
        a.goal.aux['opposition']=[.645,0.]
        return a
    if p=='fit_stack_pad_pair_catch':return keep('lift',[639,-44,1030],[1.59,-.1,.48],70)
    if p=='fit_stack_pad_pair_lift':return keep('upright',[621,-56,1096],[1.21,.09,.28],88)
    if p=='fit_stack_pad_pair_upright':
        a=keep('reserve',[660,-65,1022],[1.58,-.12,.45],48)
        a.goal.grip[:]=[-.144,.313,.205]
        return a
    if p=='fit_stack_pad_pair_reserve':
        a=keep('sink',[660,-66,929],[1.36,-.15,.42],90)
        a.goal.grip[:]=[-.146,.313,.21]
        return a
    if p=='fit_stack_pad_pair_overback':return brace('outback',[384,-123,1146],[0,-.69,0])
    if p=='fit_stack_pad_pair_outback':return brace('safe',[418,-305,1089],[0,-.72,0])
    if p=='fit_stack_pad_pair_sink':
        a=keep('setaside',[667,-73,851],[1.19,-.14,.42],91)
        a.goal.grip[:]=[-.129,.313,.218]
        return a
    if p=='fit_stack_pad_pair_setaside':
        a=keep('lowered',[670,-74,837],[1.18,-.14,.42],49)
        a.goal.grip[:]=[-.129,.313,.218]
        return a
    if p=='fit_stack_pad_pair_lowered':
        a=keep('park',h.xyz,logrot(h.R),26)
        a.goal.grip[:]=[-.233,.313,.07]
        return a
    if p=='fit_stack_pad_pair_park':
        a=keep('parkup',[645,-85,973],[1.27,-.12,.28],128)
        a.goal.grip[:]=[-.233,.313,.07]
        return a
    if p=='fit_stack_pad_pair_parkup' and status=='replan':
        a=keep('untuck',[648,-65,935],[1.37,-.11,.39],112)
        a.goal.grip[:]=[-.233,.26,.07]
        return a
    if p=='fit_stack_pad_pair_untuck':
        a=keep('above',[639,-44,1030],[1.59,-.1,.48],118)
        a.goal.grip[:]=[-.20,.23,.07]
        return a
    if p=='fit_stack_pad_pair_above':return brace('overback',[460,97,1122],[0,-.58,0])
    if p=='fit_stack_pad_pair_safe':return move('up',[622,-32,1110],[1.13,.044,.37],-.13,speed=98)
    if p=='fit_stack_pad_up':return move('away',[466,25,1132],[.55,-.21,.29],-.145)
    if p=='fit_stack_pad_away':
        b.stage='seat2'
        f.seen=[]
        f.second=False
        f.scan=0
        return b.move(o,'fit_fast_escape',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],grip=-.16,speed=145,dwell=110,aux={'head':[.5,.91]},watch='')
    b.reason='inspect pad'
    return Request('blocked',b.reason,(p,status))
