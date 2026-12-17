"""Recover the supported drive from a clear bench and align its housing with a measured socket."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def upper(f,b,o,status):
    h=o.hands['left']
    p=b.phase.removeprefix('fit_fast_isolate_finish_')
    def stop(why):
        b.reason=why
        return Request('blocked',why,(p,status))
    def move(name,x,r=None,clamp=False,s=117,d=105,flex=0.):
        a=b.move(o,'fit_fast_isolate_finish_'+name,x,side='left',rot=logrot(h.R) if r is None else r,grip=-.18,speed=s,dwell=d,
                 aux={'head':[.16,1.04],'opposition':[0.,0.],'product':[-.245,flex,-.245,0.]},watch='')
        a.goal.grip[:]=[-.043,-.18,-.032] if clamp else [-.206,-.18,-.214]
        return a
    if status!='achieved' and not (p=='search' and status=='timeout'):return stop('restack '+status)
    if p=='fit_tool_f1_hold_rest':
        return move('search',f.flange+[-267,297,173],[0.,-.34,0.])
    if 'fixture_rim' in o.points:
        v=o.points['fixture_rim']
        if norm(v[:3]-f.flange)<18:
            f.flange=v[:3]
            f.palm_yaw=v[3]
    if p=='search':
        expected=np.array([355.,138.,778.])
        q=o.search.teal
        q=q[np.linalg.norm(q-expected-[0,-19,99],axis=1)<29]
        if len(q)<3:return stop('reacquire colored face')
        center=(q.min(0)+q.max(0))/2.
        print('park face',len(q),center,q.min(0),q.max(0))
        f.motor=np.r_[center[:2]+[0.,19.],expected[2]-3]
        f.pick=f.motor+[9.,.13,43.]
        f.pose=np.array([0.,.008,.01])
        return move('over',f.pick+[0,0,171],f.pose)
    if p=='over':return move('approach',f.pick+[0,0,54],f.pose,s=91)
    if p=='approach':return move('contact',f.pick,f.pose,s=42)
    if p=='contact':return move('hold',h.xyz,f.pose,True,24,260)
    if p=='land':return move('open',h.xyz,d=321)
    if p=='open':return move('view',h.xyz+[0,0,156],s=74,d=2320)
    if p=='view':return stop('inspect unassisted drive and load access')
    if min(h.load[0],h.load[2])<.15:return stop('reacquire housing')
    if p=='hold':return move('bend',h.xyz,f.pose,True,17,409,.152)
    if p=='bend':return move('straight',h.xyz,f.pose,True,18,362)
    if p=='straight':return move('test',h.xyz+[0,0,39],f.pose,True,29,160)
    if p=='test':
        print('supported',o.palms['left'])
        if o.palms['left']['link']<920:return stop('verify top support')
        choices=[dict(clearance=92,method='direct lift if load remains balanced'),dict(clearance=113,method='higher lift to clear screws and adjacent nail')]
        k=b.select(o,dict(task='Choose overhead clearance carrying motor and pinned link together onto the last shoe. Avoid sweeping the adjacent finger.',socket=f.flange,hand=h.xyz,load=h.load,vision=o.palms['left']),choices) if b.select else 0
        f.gap=choices[k]['clearance']
        return move('rise',h.xyz+[0.,0.,f.flange[2]-f.motor[2]-39+f.gap],f.pose,True,71)
    T=rotation([0.,0.,f.palm_yaw])
    goal=f.flange+T@[28.,36.,0.]
    r=logrot(T@rotation([-.035,-.135,.218]))
    seat=goal-rotation(r)@[-8.45,-2.8,-46.9]
    if p=='rise':return move('across',seat+[0.,96.,f.gap],r,True)
    if p=='across':return move('above',seat+[0.,0.,f.gap],r,True,77)
    if p=='above':return move('lower',seat+[0.,0.,20.],r,True,54)
    if p=='lower':return move('land',seat+[0.,0.,1.],r,True,18,257)
    return stop('verify upper stack')
