"""Servo the long working side of the blade around the upright print."""
import numpy as np
from goal_harness import rotation,logrot,norm
from transfer import paired

EDGE=np.array([236.,25.,-67.])
PHASES=('open_lane','preinsert','insert','draw','tilt','press','pull','haul','sill_draw','reset_lip','hook','extract_flat','clear_bed')

def approaches():
    return [dict(goal='clear left palm and enter from side',yaw=a,validated_fallback_yaw=.32 if a==.41 else .41,priority=why) for a,why in ((.41,'nominal clearance'),(.32,'smaller rotation for restricted shoulder'))]

class Edge:
    def __init__(self,transfer,o):
        self.link=transfer.link.copy()
        self.tracked=self.link.copy()
        self.tracked_at=o.ms
        self.bed=transfer.bed.copy()
        self.u=np.array([5.,0.,5.])
        self.A=o.hands['right'].R.T@transfer.guard.frame
        self.last=self.seen=-1
        self.sag=0
        self.retry=0
        self.routes=[.41,.32,.50,.24]
        self.pull_origin=None
        self.flat=None
        self.stalls=0
        self.sill=None
        self.target=None
        self.update(o)

    def update(self,o):
        if self.last>=o.ms: return
        self.last=o.ms
        s=o.hands['right']
        # Track only recent ivory components consistent with bed and
        # observed part motion. Ignore false matches on either palm.
        choices=[p for p in o.search.ivory if abs(p[1]-self.link[1])<137 and abs(p[2]-self.bed[2])<90 and norm(p-self.tracked)<105 and min(norm(p-h.xyz) for h in o.hands.values())>55]
        if choices:
            self.tracked=min(choices,key=lambda p:norm(p-self.tracked))
            self.tracked_at=o.ms
        points=o.search.blade
        if points is None: return
        origin=s.xyz+s.R@self.u
        B=s.R@self.A
        local=(points-origin)@B
        q=local[np.all(abs(local-[235,0,-67])<[56,48,76],axis=1)]
        if len(q)<12 or np.ptp(q[:,0])<28 or np.ptp(q[:,1])<26: return
        # Pitch about the grip from many bearings to the blue surface.
        # Centreline from observed opposing blade edges, no scene labels.
        pitch=np.median(np.arctan2(-q[:,2],q[:,0])-np.arcsin(65/np.maximum(100,np.linalg.norm(q[:,[0,2]],axis=1))))
        yaw=np.mean(np.percentile(q[:,1],[4,96]))/np.mean(q[:,0])
        if abs(pitch)>.32 or abs(yaw)>.12: return
        self.A=self.A@rotation([0,pitch*.90,yaw*.84])
        # Infer small translations along the palm from grip rotation.
        angle=logrot(self.A)[1]-.7854
        self.u=np.array([np.clip(angle*16,0,12),0,np.clip(angle*20,0,13)])
        self.seen=o.ms

    @property
    def offset(self):
        return self.u+self.A@EDGE

    def pose(self):
        R=self.B@self.A.T
        return self.target-R@self.offset,logrot(R)

    def sweep(self,s,p,R):
        # Test the swept blade, hooked lip and shaft against the frame
        # opening, front sill, guide rods and build plate.
        D=logrot(R@s.R.T)
        # During recovery only, a lip already at the sill may retract
        # monotonically outward. Reject further penetration.
        initial=s.xyz+s.R@(self.u+self.A@[278,0,-75])
        floor=-33 if self.sill is not None else -20
        for t in np.linspace(0,1,21):
            rot=rotation(t*D)@s.R
            q=s.xyz+t*(p-s.xyz)+rot@self.u
            B=rot@self.A
            for local,r in (([278,0,-75],[3,21,8]),([236,0,-67],[45,26,6]),*(( [x,0,-42-.25*(x-113)],[11,10,10]) for x in range(13,222,20))):
                x,y,z=q+B@local-self.bed
                dx,dy,dz=abs(B)@r
                if x+dx<-203: continue
                if abs(y)+dy>160 or z+dz>271: return False
                if z-dz<floor:
                    if self.sill is None or local[0]!=278 or x+self.bed[0]>initial[0]+.1 or z+self.bed[2]<initial[2]-.1:return False
                if x+dx>-140 and (abs(y)+dy>117 or z-dz<5): return False
        return True

    def goal(self,o,phase):
        self.update(o)
        s=o.hands['right']
        if not paired(s) or self.seen<0 or self.last-self.seen>1900: return None
        # Place the working side behind the visible front face, then
        # move along its outward normal to sweep the print toward us.
        yaw=self.routes[self.retry]
        self.B=rotation([0,0,yaw])@rotation([0,-.086 if phase in ("tilt","press","pull") else .094,0])
        front=self.link.copy()
        front[2]=self.bed[2]+46
        if phase=='open_lane':
            self.target=np.array([self.bed[0]-309,front[1]-35,front[2]+30])
        elif phase=='preinsert':
            self.target=front+[-45,-37,8]
        elif phase=='insert':
            self.target=front+[26,-29,0]
        elif phase=='draw':
            self.sag=float(np.clip((logrot(self.A)[1]-1.235)*145,0,18))
            self.target=front+[26,-29,0]+[-12,80,-10+self.sag]
        elif phase=='tilt':
            self.target=front+[14,51,-6+self.sag]
        elif phase=='press':
            self.target=front+[14,51,-25+self.sag*.12]
        elif phase=='pull':
            if self.pull_origin is None:self.pull_origin=self.target.copy()
            self.target=self.pull_origin+[-95,-6,0]
        elif phase=='sill_draw':
            if self.sill is None:
                self.sill=s.xyz+s.R@self.offset
                self.sill_R=s.R@self.A
            self.B=self.sill_R
            self.target=self.sill+[-112,0,4]
        elif phase=='haul':
            # Keep the lip behind a part already moving toward the opening.
            self.B=rotation([0,0,yaw])@rotation([0,-.086,0])
            self.target=self.pull_origin+[-215,-6,0]
        elif phase in ('reset_lip','hook','extract_flat','clear_bed'):
            # Lower only after passing the far side of the new footprint.
            # Approximate 25 mm wide link and 42 mm return lip offset.
            self.B=rotation([0,0,yaw])@rotation([0,.026,0])
            x,y,z=self.flat
            bed=self.bed[2]
            high=max(z+38,bed+52)
            low=bed+24
            if phase=='reset_lip':
                self.B=rotation([0,0,yaw])@rotation([0,-.086,0])
                self.target=np.array([x+4,y-5,high])
            if phase=='hook': self.target=np.array([x+4,y-5,low])
            if phase=='extract_flat': self.target=np.array([x-94,y-5,low])
            if phase=='clear_bed': self.target=np.array([x-112,y-5,bed-1])
        p,r=self.pose()
        if not self.sweep(s,p,rotation(r)):return None
        return p,r
