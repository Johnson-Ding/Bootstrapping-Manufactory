"""Give the left hand access to the inner screw by clearing the second socket."""
import numpy as np
from goal_harness import norm,logrot
from runtime import Request

def isolate(f,b,o,status):
    p=b.phase.split('fit_fast_isolate')[-1]
    h=o.hands['left']
    def stop(why):
        b.reason=why
        return Request('blocked',why,(p,status))
    def move(n,x,grip=False,speed=111,dwell=110,r=(0.,.008,.01)):
        a=b.move(o,'fit_fast_isolate'+n,x,rot=r,side='left',grip=-.18,speed=speed,dwell=dwell,
                 aux={'head':[.08,.97],'opposition':[0.,0.],'product':[.23,0.,-.245,0.]},watch='')
        a.goal.grip[:]=[-.043,-.18,-.032] if grip else [-.206,-.18,-.214]
        return a
    if status!='achieved':return stop('clearance '+status)
    if p=='fit_fast_return':
        hit=[v for v in o.points.get('crown',[]) if norm(v-f.base-[-47.5,22.,10.5])<4.]
        f.third_confirmed=bool(hit)
        f.verify_third=False
        f.motor=f.base+[28.,36.,-5.5]
        f.entry=f.motor+[14.,1.,35.]
        return move('pass',f.entry+[-104,74,159],r=[0,-.28,0])
    if p in ('pass','over','enter'):
        f.entry=f.motor+[9.,.13,42.6]
    if p=='pass':
        return move('over',f.entry+[0,0,141])
    if p=='over':
        return move('enter',f.entry+[0,0,53],speed=73)
    if p=='enter':
        return move('low',f.entry,speed=56)
    if p=='low':
        return move('take',h.xyz,True,25,234)
    if p=='bench':
        return move('open',h.xyz,False,32,330,logrot(h.R))
    if p=='open':
        return move('away',h.xyz+[0,0,143],False,87,180,logrot(h.R))
    if p=='away':
        f.isolated=True
        return b.move(o,'fit_fast_return',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],grip=-.16,speed=140,dwell=110,aux={'head':[.5,.91],'opposition':[.05,0.]},watch='')
    if min(h.load[0],h.load[2])<.15:return stop('no opposing drive contact')
    if p=='take':
        return move('test',h.xyz+[0,0,76],True,33,145)
    if p=='test':
        print('palm support',o.palms['left'])
        if o.palms['left']['link']<1050:return stop('upper link outside palm')

        f.transit=b.select(o,dict(task='Clear the right drive and printed link from the palm so the adjacent screw can be reached. Assess grasp and choose clearance for steady lift.',casing=f.motor,hand=h.xyz,load=h.load,screw=f.third_confirmed),[dict(clearance=88),dict(clearance=112)]) if b.select else 0
        return move('up',h.xyz+[0,0,53 if f.transit else 32],True,86,112,logrot(h.R))
    if p=='up':return move('back',h.xyz+[-28,123,0],True,107,120,logrot(h.R))
    if p=='back':return move('rest',f.base+[-126,174,116],True,115,115,logrot(h.R))
    if p in ('rest','approach'):
        from goal_harness import rotation
        r=[-.037,-.194,.19]
        park=np.array([355.,138.,778.])-rotation(r)@[-13,1,-46.]
        if p=='rest':return move('approach',park+[0,0,49],True,111,115,r)
        return move('bench',park,True,42,170,r)
    return stop('check supported link')
