"""Move the unloaded F2 shoe before returning the pinned column."""
import numpy as np
from goal_harness import logrot,norm
from runtime import Request

def transfer(f,b,o,status):
    p=b.phase.removeprefix('fit_fast_plate_')
    h=o.hands['left']
    def stop(why):
        b.reason=why
        return Request('blocked',why,(p,status))
    spread=[-.18]*3
    pinch=[-.06,-.06,-.01]
    def move(name,x,r=(0,-.025,0),grip=spread,speed=141,dwell=118,head=(.51,.94)):
        goal=b.move(o,'fit_fast_plate_'+name,x,rot=r,side='left',grip=grip[0],speed=speed,dwell=dwell,
                    aux={'head':list(head),'opposition':[0.,0.],'product':[-.245,0.,-.245,0.]},watch='')
        goal.goal.grip[:]=grip
        return goal
    if status!='achieved':return stop(p+' '+status)
    if p=='fit_tool_f1_hold_rest':
        b.stage='plate'
        f.edges=[]
        return move('out',[246,138,1060],[0,-.47,0])
    if p=='out':return move('gate',[252,389,1038],[0,-.8,0])
    if p=='gate':return move('scan',[244,550,1100],[0,-1.2,0],head=(.51,.87),dwell=355)
    if p in ('scan','view','inspect'):
        f.edges.extend(o.search.shoes)
        if p=='scan':return move('view',h.xyz,logrot(h.R),head=(.51,1.07),dwell=315)
        if p=='view':return move('inspect',h.xyz,logrot(h.R),head=(.49,.93),dwell=285)
        if not f.edges:return stop('shoe obscured')
        f.foot=np.median(f.edges,0)
        routes=[dict(lift=184),dict(lift=207)]
        i=b.select(o,dict(task='Transfer bare F2 shoe first. Check edges and choose clearance above the glass gate and parked upright column.',shoe_views=f.edges,palm=f.base),routes) if b.select else 0
        f.top=f.foot[2]+24.25+routes[i]['lift']
        return move('poise',f.foot+[0,0,74])
    if p=='poise':return move('lower',f.foot+[0,0,24.25],speed=60)
    if p=='lower':return move('close',h.xyz,grip=pinch,speed=28,dwell=170)
    if p in ('close','test','rise','in','pass','high','down') and min(h.load)<.1:
        return stop('plate contact lost')
    if p=='close':return move('test',h.xyz+[0,0,16],grip=pinch,speed=37,dwell=140)
    if p=='test':return move('rise',[*h.xyz[:2],f.top],grip=pinch)
    if p=='rise':return move('in',[234,h.xyz[1],f.top],grip=pinch)
    if p=='in':return move('pass',[234,123,f.top],grip=pinch)
    seat=f.base+[29.,32.9,0.]
    def dock(name,x,u=pinch,speed=127,dwell=140):
        return move(name,x,[.041,-.024,-.013],u,speed,dwell,(0.,.94))
    if p=='pass':return dock('high',seat+[0,0,184.])
    if p=='high':return dock('down',seat+[0,0,55.],speed=87)
    if p=='down':return dock('low',seat+[0,0,30.5],speed=34)
    if p=='low':return dock('trim',h.xyz+[-.96,-.75,-.95],speed=8,dwell=210)
    if p=='trim':return dock('easy',h.xyz,[-.089,-.089,-.15],6,70)
    ease=[-.183,-.183,-.25]
    if p=='easy':return dock('release',h.xyz,ease,15,305)
    if p=='release':return dock('away',h.xyz+[0,0,155],ease,114,230)
    if p=='away':
        f.scan=0
        f.seen=[]
        f.second=False
        b.stage='seat2'
        return b.move(o,'fit_fast_return',[254.,141.,1039.],side='left',rot=[0,-.31,-.1],grip=-.16,speed=140,dwell=135,aux={'head':[.5,.91],'opposition':[.05,0.]},watch='')
    return stop('check plate rim')
