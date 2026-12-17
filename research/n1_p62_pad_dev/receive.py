"""Left palm retrieval of a displaced print, using camera samples in mm."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request
from retention import opposition

class Receiver:
    def __init__(self,ms,link):
        self.last=np.array(link)
        self.seen=ms
        self.option=0
        self.contact=False
        self.start=self.last.copy()
        self.goal=None
        self.postures=[(-.05,.62),(-.13,.71),(-.05,.4),(-.17,.48)]

    def locate(self,o):
        points=[q for q in o.search.ivory if norm(q-self.last)<110 and 770<q[2]<891 and min(norm(q-h.xyz) for h in o.hands.values())>35]
        if points:
            self.last=min(points,key=lambda q:norm(q-self.last))
            self.seen=o.ms
        return self.last

    def step(self,b,o,status):
        h=o.hands['left']
        r=o.hands['right']
        def left(phase,x,grip=.13,speed=125,dwell=30):
            return b.move(o,'receive_'+phase,x,grip=grip,side='left',rot=self.rot,speed=speed,dwell=dwell,watch='')
        phase=b.phase
        if phase=='receive_begin':
            # Rest the scraper on its current support and open before
            # moving the other hand through the overlapping workspace.
            b.guard=b.reviewing=b.edge=b.transfer=None
            b.loaded=b.held=False
            return b.move(o,'park_tool',grip=-.16,rot=logrot(r.R),watch='',dwell=120)
        if phase=='park_tool' and status=='achieved':
            return b.move(o,'park_clear',r.xyz+[-45,-100,70],grip=-.16,rot=logrot(r.R),watch='',speed=110)
        if phase=="receive_lower" and norm(h.xyz-self.goal)<20:
            self.contact=bool(self.contact or max(h.load)>.12 or h.xyz[2]-self.goal[2]>4)
            self.anchor=h.xyz.copy()
            return left("bite",h.xyz+[-22,0,-1],.15,60)
        if phase=="receive_bite" and self.anchor[0]-h.xyz[0]>10:
            return left("draw",h.xyz+[-104,0,-3],.16,85)
        if phase=='receive_draw' and self.anchor[0]-h.xyz[0]>78:
            return left('verify',h.xyz+[-87,-12,166],-.11,155,125)
        if phase=='receive_verify':
            candidates=[q for q in o.search.ivory if 775<q[2]<819 and abs(q[1]-self.start[1])<105 and self.start[0]-215<q[0]<self.start[0]-35 and q[0]<638]
            if candidates and self.contact:
                q=min(candidates,key=lambda q:norm(q-self.last))
                b.receiver=None
                b.evidence['remove']={'ms':o.ms,'observation':{'link':q,'support':'left'}}
                return b.move(o,'receive_let_go',h.xyz,grip=-.16,side='left',rot=logrot(h.R),aux={'head':[.51,.94]},dwell=260)
            status='replan'
        if status!='achieved'  and phase.startswith('receive_'):
            self.option+=1
            self.contact=False
            if self.option>=len(self.postures):
                b.reason='left receiving orientations obstructed'
                return Request('blocked',b.reason,(phase,status))
            phase='recover'
        if phase in ('park_clear','park_tool','recover'):
            x=self.locate(o)
            pitch,yaw=self.postures[self.option]
            self.rot=logrot(rotation([0,pitch,0])@rotation([0,0,yaw]))
            self.goal=x+[-16,9,22]
            return left('above',self.goal+[-48,-28,90])
        if phase=='receive_above':
            x=self.locate(o)
            if self.seen==o.ms and norm(x-self.goal-[16,-9,-22])<13:self.goal=x+[-16,9,22]
            return left('lower',self.goal,speed=65)
        if phase=='receive_lower':
            return left('close',h.xyz,.13,dwell=160)
        if phase=='receive_close':
            # Outward drag at support height. The two finger banks must
            # still be observed before attempting a subsequent lift.
            self.contact=bool(self.contact or max(h.load)>.12 or h.xyz[2]-self.goal[2]>4)
            self.anchor=h.xyz.copy()
            return left('draw',h.xyz+[-115,0,1],.13,75)
        if phase=='receive_draw':return self.step(b,o,'replan') if status=='achieved' else None
        raise ValueError(phase)
