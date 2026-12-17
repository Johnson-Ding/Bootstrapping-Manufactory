"""Service both F2 seats relative to the newly observed deck rim."""
from goal_harness import norm,logrot,rotation
import numpy as np
from runtime import Request

def drive(f,b,o,status):
    p=b.phase.removeprefix('fit_tool_f1_hold_final_')
    h=o.hands['right']
    l=o.hands['left']
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    def move(n,x,r=None,speed=140,dwell=118,power=0.,left=False):
        return b.move(o,'fit_tool_f1_hold_final_'+n,x,side='left' if left else 'right',rot=logrot(h.R) if r is None else r,grip=-.15 if left else .21,speed=speed,dwell=dwell,aux={'head':[0.,.91],'power':[power],'product':[-.245,0.,-.245,0.]},watch='')
    if h.load[2]<.1:return stop('driver lost thumb support')
    if status!='achieved' and p not in ('brace','seek','feed','settle'):return stop('drive '+p+' '+status)
    if p=='fit_tool_f1_lift':
        return move('clear',f.flange+[11.,-177,266.])
    view=o.points.get('fixture_rim')
    if view is not None and norm(view[:3]-f.flange)<15:
        print('rim update',view)
        f.flange=view[:3].copy()
        f.palm_yaw=view[3]
    T=rotation([0,0,f.palm_yaw])
    if p=='clear':
        f.inner=True
        b.stage="tight2"
        f.axis=np.array([.183,.048,0])
        return move('stage',f.flange+[-108,185,89],[0,0,.58],121,175,left=True)
    if p=='stage':return move('brace',f.flange+T@[-97.,91.,23.],[0,-.08,.87],95,205,left=True)
    seat=f.flange+T@([8.5,22.,0.] if f.inner else [47.5,50.,0.])
    face=o.points.get('driver_axis')
    if face is not None:print('observed axis',p,face.round(3))
    if p=='brace':return move('sky',h.xyz+[0.,0.,55],f.axis,95)
    bias=np.array([9.5,.4,0] if f.inner else [5.12,3.46,0.])
    if p in ('sky','retreat'):
        f.goal=seat
        return move('over',seat+bias+[0.,0.,296 if f.inner else 237.],f.axis,112)
    if p=='over':return move('align',f.goal+bias+[0.,0.,174.],f.axis,75)
    if p=='align':
        options=[dict(method='low torque slow reverse to feel for slot',power=-2.6),dict(method='broader reverse to find thread after slipping',power=-4.)]
        k=b.select(o,dict(task='Choose reverse probe for M3 based on wrist tracking and support trends. Avoid excessive side pressure.',face=face,tip_shaft=o.points.get('shaft'),support=l.load,wrist=h.xyz,grasp=h.load,goal=f.goal),options) if b.select else 0
        f.power=options[k]['power']
        return move('lower',f.goal+bias+[0.,0.,159.4],f.axis,23,185)
    if p=='lower':return move('seek',f.goal+bias+[0.,0.,156.9],f.axis,5,980,f.power)
    if p=='seek':
        if norm(h.xyz-f.goal-bias-[0.,0.,156.9])>3.:return move('unload',h.xyz+[0.,0.,6.],speed=10)
        return move('feed',h.xyz+[.16,.12,-2.18],speed=5,dwell=5450,power=9.)
    if p=='feed':return move('settle',h.xyz,speed=8,dwell=515)
    if p=='settle':
        if not f.inner:return move('free',h.xyz+[0,0,112],speed=83)
        f.inner=False
        b.stage="tight3"
        return move('retreat',h.xyz+[0,0,85],speed=83)
    if p=='free':
        return move('up',h.xyz+[0.,0.,62.],speed=95)
    if p=='up':
        return move('unbrace',l.xyz+[-36,128,144],logrot(l.R),120,left=True)
    if p=='unbrace':
        return move('out',f.flange+[42,-165,291],speed=148)
    if p=='out':
        return b.move(o,'fit_tool_f1_hold_tray',f.grasp+[36,206,203],side='right',rot=[.20,.059,0],grip=.21,speed=157,dwell=110,aux={'head':[-.43,.95],'power':[0.]},watch='')
    return stop('verify tool seating')
