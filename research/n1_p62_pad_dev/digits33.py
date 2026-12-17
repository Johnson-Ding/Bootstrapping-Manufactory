"""Locate the other two fingers and carry them to the observed palm."""
import numpy as np
from goal_harness import rotation,logrot,norm

def digit(f,b,o,phase,status):
    def go(name,side,p,R,grip,head,speed=144,dwell=140):
        if name!='park' and hasattr(f,'spread'):aux=[0.,f.spread] if side=='right' else [f.spread,0.]
        else:aux=[0.,0.]
        plan=b.move(o,'fit_link_pinpadshoedigit'+name,p,side=side,rot=logrot(R),grip=grip,speed=speed,dwell=dwell,aux={'head':list(head),'opposition':aux},watch='')
        if name!='park' and hasattr(f,'fingers'):plan.goal.grip[:]=f.fingers
        return plan
    h=o.hands['left']
    if phase=='digitwithdraw' or phase.startswith('digitbolt'):
        from hardware33 import fasten
        return fasten(f,b,o,phase,status)
    if phase=='check':
        order=['thumb','f1'] if f.route=='tilt' else ['f1','thumb']
        f.which=order[b.select(o,dict(task='A transfer reached the palm. Select a clear next finger assembly for upright pickup. Avoid shifting seated parts.',palm=f.deck,previous=b.stage,arm=h.xyz,lane=f.route),[dict(select=k) for k in order]) if b.select else 0]
        b.stage=f.which
        return go('park','left',h.xyz+[-148,113,59],rotation([0,-.53,.23]),-.15,(-.51,.89) if f.which=='thumb' else (.51,.965))
    side='right' if f.which=='thumb' else 'left'
    sign=-1 if side=='right' else 1
    h=o.hands[side]
    points=o.search.tray
    look=(.51*sign,.89)
    if phase=='digitpark':
        sole=points['shoe']
        candidates=sole[(abs(sole[:,2]-790.)<1.65)&(sign*sole[:,1]>290)]
        print('flanges',candidates.round(1).tolist()[:6])
        if len(candidates)>9:
            typical=np.median(candidates,axis=0)
            patch=candidates[np.linalg.norm(candidates-typical,axis=1)<38]
            if len(patch)>9:
                f.component=(np.min(patch,0)+np.max(patch,0))*.5
                f.component[0]=patch[:,0].min()+24
                f.component[2]=np.median(patch[:,2])-5.
                print('observed shoe',f.component)
                f.pitch=-.988 if f.which=='thumb' else -1.04
                f.spread=.74
                f.fingers=[-.208,-.25,-.208]
                f.digit_frame=rotation([0,0,-.292])@rotation([0,f.pitch,0])@rotation([0,0,.37])
                f.inside=f.component+[-6.4,8.9,31.8]
                return go('via',side,f.inside+[-149,sign*(-48),119],rotation([0,0,-.36])@rotation([0,-1.1,0]),-.16,look,speed=146)
    if phase=='digitvia':
        return go('approach',side,f.inside+[-8,-5,79],f.digit_frame,-.16,look,speed=142)
    if phase=='digitapproach':
        return go('low',side,f.inside,f.digit_frame,-.16,look,speed=75)
    if phase=='digitlow' and norm(h.xyz-f.inside)<7.:
        f.fingers=[-.005,-.25,-.005]
        return go('grip',side,f.inside,f.digit_frame,-.16,look,speed=32,dwell=250)
    if phase=='digitgrip':
        return go('up',side,h.xyz+[0,0,22],f.digit_frame,-.16,look,speed=49,dwell=100)
    if phase=='digitup' and min(h.load[0],h.load[2])>.13:
        f.lifted=h.xyz
        return go('lift',side,h.xyz+[0,0,114],f.digit_frame,-.16,look,speed=104,dwell=92)
    if phase=='digitlift' and min(h.load[0],h.load[2])>.13:
        f.digit_plan=b.select(o,dict(task='Thumb housing leans against palm after lifting. Infer rotation from wrist occlusion and level over thumb socket, monitor slip.',pixels=o.palms[side],deck=f.deck,load=h.load,lane=f.route),[dict(method='rotate partially first then level'),dict(method='level during transfer')]) if b.select else 0
        near=o.palms[side]['link']>1600
        contact=.745 if f.route=='tilt' else .735
        lean=contact*f.pitch if near else 0.
        f.axis=rotation([-.142 if near else 0.,lean,-.268 if near else 0.])
        f.end=rotation([0,0,.0])@f.axis.T@h.R
        # Pivot about the opposed points on the flange, not the TCP.
        offset=h.R.T@(f.component-f.inside)
        f.pinched=offset
        f.socket=f.deck+([0.,-36.,0.] if sign<0 else [-28.,36.,0.])
        f.drop=f.socket-f.end@offset+np.array([-4.55,-4.35,-3.55])
        mid=h.R if f.digit_plan==0 else f.end
        return go('carry',side,f.socket-mid@offset+[0.,92*sign,66.],mid,-.16,(-.19,.81),speed=138,dwell=140)
    if phase=='digitcarry':
        return go('over',side,f.drop+[0,0,42],f.end,-.16,(-.19,.81),speed=90)
    if phase=='digitover' and status=='achieved':
        return go('seat',side,f.drop+[0,0,3],f.end,-.16,(-.19,.81),speed=37,dwell=230)
    if phase=='digitseat':
        f.fingers=[-.19,-.25,-.19]
        return go('release',side,h.xyz,h.R,-.16,(-.19,.81),dwell=280)
    if phase=='digitrelease':
        f.fingers=[-.235,-.25,-.235]
        f.exit=rotation([-.093 if f.route=='tilt' else -.052,0,0])@h.R
        return go('free',side,h.xyz+[1.,3.5,16],f.exit,-.16,(-.19,.81),speed=45,dwell=84)
    if phase=='digitfree':
        return go('withdraw',side,h.xyz+[-23,0,129],f.exit,-.16,(-.19,.81),speed=99,dwell=190)
    return go('look',side,h.xyz,h.R,-.16,look,dwell=975)
