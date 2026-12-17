from goal_harness import logrot,rotation,norm
from runtime import Request
import numpy as np

class Post:
    def __init__(self,mount,faces):
        self.mount=mount
        self.faces=faces
        self.attempt=0

    def step(self,b,o,status):
        h=o.hands['left']
        phase=b.phase
        if 'palm_face' in o.points:self.base=o.points['palm_face']
        if getattr(b,'program_mode',False) and phase=='fit_link_view':
            # Keep the left hand empty and away from the loose link.
            return b.move(o,'fit_mount_clearance',h.xyz+[-80,-46,98],side='left',grip=-.15,
                          rot=[0,-1.29,0],aux={'head':[.51,.98]},watch='')
        if phase in ('fit_mount_clearance','fit_pad_lift') or hasattr(self,'palm'):
            if not hasattr(self,'palm'):
                from palm import Palm
                self.palm=Palm(getattr(self,'base',None))
            return self.palm.step(b,o,status)
        def move(n,x,grip=-.15,speed=155,dwell=55,R=None):
            a=b.move(o,'fit_pad_'+n,x,side='left',grip=grip,rot=logrot(h.R if R is None else R),speed=speed,dwell=dwell,aux={'head':[.51,.98]},watch='')
            if n!='look':
                a.goal.aux['opposition']=[.05,0.]
                a.goal.grip[:]=[grip,.313,grip+.005]
            return a
        def stop(reason):
            b.reason=reason
            return Request('blocked',reason,(phase,status))
        if phase=='fit_link_view':
            return move('look',h.xyz+[-80,-46,98],R=rotation([0,-1.29,0]))
        if phase in ('fit_pad_look','fit_pad_back'):
            if not self.faces:return stop('missing teal face depth')
            self.center=np.median(self.faces,0)
            self.strategy=b.select(o,dict(task='Pinch the thin tactile pad, keep the seated link undisturbed. Pick approach with best lateral clearance and support.',face=self.center,seat=self.mount),[dict(pinch='across narrow edges'),dict(pinch='across opposing corners')])
            self.R=rotation([0,0,.12+.09*self.strategy])@rotation([0,-.008,0])
            self.goal=self.center-self.R@[-14.,-.7,-21.65]
            return move('over',self.goal+[0,0,113],-.12,R=self.R)
        if phase=='fit_pad_over' and status=='achieved':
            return move('lower',self.goal+[0,0,6],-.126,95,R=self.R)
        if phase=='fit_pad_lower':
            return move('contact',self.goal,-.12,23,R=self.R)
        if phase=='fit_pad_contact':
            return move('bite',self.goal-[0,0,1.5],-.033,26,200,R=self.R)
        if phase=='fit_pad_bite':
            return move('probe',h.xyz+[0,0,15],-.033,25,170,R=self.R)
        if phase=='fit_pad_probe' and (max(h.load)>.1 or max(h.flex[[0,2]])<-.04):
            return move('lift',h.xyz+[0,0,103],-.033,75,120,R=self.R)
        return stop('unconfirmed pad grasp '+phase)
