"""Bench assembly from calibrated RGB-D and hand encoders."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request
def find_parts(xyz,rgb,masks):
    from perception import components
    x,y,z=xyz.transpose(2,0,1)
    # The short clevis top is orange. Refine the center using the
    # vertical planes of the 26 x 37.2 mm motor housing.
    tops=masks['orange']&(y>230)&(z>817)&(z<846)
    motors=[]
    for c,span,n in components(tops,xyz,2):
        if span>20:continue
        near=xyz[(abs(x-c[0])<21)&(abs(y-c[1])<26)&(z<c[2]-15)&(z>c[2]-43)]
        side=near[abs(near[:,0]-c[0]+13)<4,0]+13
        back=near[abs(near[:,1]-c[1]+18.6)<4,1]+18.6
        if len(side)>=3 and len(back)>=3:
            motors.append(np.array([np.median(side),np.median(back),c[2]-50]))
    shoes=[]
    for c,span,n in components((y>230)&(z>788)&(z<792)&(masks['shoe']|masks['orange']),xyz,5):
        if not 22<span<73:continue
        tile=xyz[(abs(x-c[0])<29)&(abs(y-c[1])<24)&(abs(z-c[2])<1)]
        if len(tile)<15 or np.sum((abs(x-c[0])<29)&(abs(y-c[1])<24)&(z>c[2]+6)&(z<c[2]+63))>=6:continue
        shoes.append((tile.max(0)+tile.min(0))*.5-[0,0,5])
    return tuple(motors),tuple(shoes)

class Fit:
    def __init__(self):
        self.called=False
        self.faces=[]
        self.released=False
        self.opt=0
        self.views=iter([(.50,.81),(.50,1.17),(.33,.93),(.51,.62)])
        self.motor=self.seat=None
        self.rot=logrot(rotation([0,-.26,0])@rotation([0,0,.57]))
    def step(self,b,o,status):
        h=o.hands['left']
        self.remember(o)
        phase=b.phase
        def move(name,p,f=-.15,rot=None,speed=145,dwell=80,head=(.51,.94)):
            return b.move(o,'fit_'+name,p,grip=f,side='left',rot=self.rot if rot is None else rot,speed=speed,dwell=dwell,aux={'head':list(head)},watch='')
        if phase=='receive_let_go':
            b.stage='motor'
            return move('look',h.xyz+[77,-91,120],head=(.51,.85))
        if o.search.motors and phase in ('fit_look','fit_outside','fit_over'):
            self.motor=o.search.motors[0]
        if o.search.shoes:self.seat=o.search.shoes[0]
        if phase=='fit_look' and self.motor is not None:
            self.rot=logrot(rotation([0,0,.55])@rotation([0,-.20,0]))
            # Go around the free end of the door before turning into the tray.
            return move('inside',self.motor+[-172,-375,325])
        if phase=='fit_inside':
            return move('outside',self.motor+[-172,-85,316])
        if phase=='fit_outside':
            return move('over',self.motor+[-14,0,142])
        if phase=='fit_over' and status=='achieved':
            self.rot=np.zeros(3)
            self.offset=np.array([14.,0.,-47.])
            return move('lower',self.motor-self.offset,-.14,speed=85)
        if phase=='fit_lower' and norm(h.xyz+self.offset-self.motor)<7:
            return move('close',h.xyz,.115,dwell=220)
        if phase=='fit_close':
            self.anchor=h.xyz
            self.grasp_ms=o.ms
            return move('lift',h.xyz+[0,0,25],.115,speed=90,dwell=42)
        if phase in ('fit_lift','fit_carry','fit_seat'):
            from retention import opposition
            paired=opposition(h) or (max(h.load)==0 and np.ptp(h.flex)>.03 and o.palms['left']['motor']>=5)
            if paired and self.seat is not None:
                # Compensate deloading of the offset finger pair during
                # transfer. Estimate duration from path length and timestep.
                lag=norm(self.seat-self.motor)/155 if phase=='fit_lift' else 0
                elapsed=(o.ms-self.grasp_ms)/1000
                self.rot=np.array([0.,0.,-min(.112,.022+.032*(lag+elapsed))])
                goal=self.seat-rotation(self.rot)@self.offset+[0,.7,0]
                if phase=='fit_lift':
                    return move('carry',goal+[0,0,15],.115,speed=155)
                if phase=='fit_carry':
                    return move('seat',goal+[0,0,-.8],.115,speed=36,dwell=150)
                return move('release',h.xyz,-.18,rot=logrot(h.R),speed=42,dwell=270)
        if phase=='fit_release':
            return move('inspect',h.xyz+[0,0,92],-.18,rot=logrot(h.R))
        if phase=='fit_inspect':
            self.released=max(h.load)<.11 and max(abs(h.flex+.18))<.02
            return move('check',h.xyz+[-205,50,30],-.14)
        if phase in ('fit_check','fit_look') and self.released and self.seat is not None:
            cloud=o.search.dark
            local=cloud-self.seat
            mask=(abs(local[:,0]+13)<2)&(abs(local[:,1])<18)&(local[:,2]>7)&(local[:,2]<33)
            if mask.sum()>=4 and np.ptp(local[mask,2])>12:
                b.evidence['motor']={'ms':o.ms,'observation':{'seat':self.seat,'side':cloud[mask]}}
                b.stage='link'
                b.phase='fit_link'
                return self.yoke(b,o,'achieved',move)
        if phase.startswith('fit_link') or hasattr(self,'post'):
            return self.yoke(b,o,status,move)
        if phase=='fit_over':
            return move('inside',self.motor+[-205,-390,295])
        if phase not in ('fit_look','fit_check'):
            self.motor=None
            self.opt+=1
            return move('check',h.xyz+[-38,-8,74],-.14)
        if phase=="fit_check":
            self.motor=None
            phase='fit_look'
        if phase=='fit_look':
            target=next(self.views,None)
            if target:return move('look',h.xyz,rot=logrot(h.R),head=target)
            b.reason='unresolved motor and seat'
            return Request('blocked',b.reason,(phase,status))
        raise ValueError(phase)

    def yoke(self,b,o,status,move):
        phase=b.phase
        h=o.hands['left']
        if phase=='fit_link':
            q=o.search.white
            hint=b.evidence['remove']['observation']['link']
            q=q[np.linalg.norm(q-hint,axis=1)<95]
            if len(q)<8:
                b.reason='no clear depth on link'
                return Request('blocked',b.reason,(phase,status))
            _,_,axes=np.linalg.svd(q[:,:2]-q[:,:2].mean(0),full_matrices=False)
            u=axes[0]*np.sign(axes[0,0])
            yaw=np.arctan2(u[1],u[0])
            U=rotation([0,0,yaw])
            local=q@U
            center=(local.max(0)+local.min(0))/2
            self.link=U@(center+[-.5,0,-12.5])
            self.yaw=yaw
            # Estimate the hinge frame from the face and account for
            # settling toward the single thumb during reorientation.
            self.face=U@rotation([0,0,.115])@rotation([0,np.pi/2,0])
            self.pick_center=self.link-self.face[:,2]*72

            self.pick_rot=logrot(rotation([.2,0,0])@U)
            self.rot=self.pick_rot
            self.route=getattr(b,'lane','clear')
            choices={'clear':('clear fallen neighboring finger by a low side push','use a shorter side push'),
                     'tilt':('rotate the wrist before approach, keep the grasp higher','keep more clearance with the thumb'),
                     'sweep':('raise contact and displace neighbor laterally','move along the free approach edge')}
            self.option=0
            if b.select:
                self.option=b.select(o,dict(task='seat printed clevis on drive, avoid adjacent loose finger during placement',link=self.link,axis=self.yaw,motor=self.seat,observed_support=o.search.motors),
                  [dict(strategy=z,alternative=choices[self.route][1-i]) for i,z in enumerate(choices[self.route])])
            self.obstacle=next((x for x in o.search.motors if self.seat[0]-194<x[0]<self.seat[0]-60 and abs(x[1]-self.seat[1])<65),None)
            self.pitch=dict(clear=.0,sweep=.015,tilt=.03)[self.route]
            self.extra={'clear':7.,'sweep':10.,'tilt':14.}[self.route]+self.option
            self.adjust=0
            self.trials=[]
            self.pick_rot=logrot(rotation([.20,0,0])@U@rotation([0,self.pitch,0]))
            if self.route in choices:
                self.rot=np.array([.0,-.05,.0])
                contact=self.seat+[-167,-57,0] if self.obstacle is None else self.obstacle+[-29,-56,0]
                self.side=contact.copy()
                self.side[2]=self.seat[2]+28
                return move('link_clear',self.side+[0,0,109],.115)
            self.pick_rot=logrot(rotation([.18,0,0])@U@rotation([0,.14 if self.option else .21,0]))
            self.rot=self.pick_rot

            return move('link_out',h.xyz+[-55,-37,49],-.15)
        if phase=='fit_link_clear':
            return move('link_touch',self.side,.115,speed=95)
        if phase=='fit_link_touch':
            return move('link_push',h.xyz+[8,148 if not self.option else 149,0],.115,speed=86)
        if phase=='fit_link_push':
            return move('link_away',h.xyz+[0,-26,162],.115)
        if phase=='fit_link_away':
            self.rot=self.pick_rot
            return move('link_out',[235,h.xyz[1]-24,h.xyz[2]+35],-.15)
        if phase=='fit_link_out':
            return move('link_in',h.xyz+[0,-302,0],-.15)
        if phase=='fit_link_in':
            return move('link_hover',self.link+[-8,-34,125],-.15)
        if phase=='fit_link_hover':
            return move('link_lower',self.link+[-6,-7,22]+rotation([0,0,self.yaw])@[self.extra,-7,0],-.15,speed=69)
        if phase=='fit_link_lower':
            return move('link_close',h.xyz,.14,dwell=140)
        if phase=='fit_link_close':
            if h.xyz[2]>self.link[2]+43 or norm(h.xyz-self.link)>65 or (max(h.load)<.1 and np.ptp(h.flex)<.018):
                self.extra=max(0,self.extra-8)
                return move('link_release',h.xyz,-.16,dwell=135)
            self.was_loaded=max(h.load)>.12
            self.anchor=h.xyz.copy()
            self.grip=h.R.T@rotation([-.063,.012,.02])@self.face
            self.local=h.R.T@(self.pick_center-h.xyz)
            return move('link_lift',h.xyz+[0,0,89],.14,speed=72,dwell=100)
        if phase in ('fit_link_lift','fit_link_back','fit_link_tray','fit_link_upright'):
            from retention import opposition
            if opposition(h) or (not self.was_loaded and max(h.load)==0 and np.ptp(h.flex)>.03 and o.palms['left']['link']>=18):
                if phase=='fit_link_lift':return move('link_back',[243,h.xyz[1]-13,h.xyz[2]+33],.14,speed=154)
                if phase=='fit_link_back':return move('link_tray',h.xyz+[0,290,0],.14)
                if phase=='fit_link_tray':
                    # The measured pickup face fixes roll; compensate
                    # small passive rotation while the lower pad seats.
                    self.grip=self.grip@rotation([.066,-.055,.035])
                    self.rot=logrot(rotation([0,0,.01])@self.grip.T)
                    return move('link_upright',self.seat+[-70,0,210],.14)
                close=[q for q in o.search.motors if norm(q-self.seat)<6]
                if close:self.mount=close[0]
                else:self.mount=self.seat
                self.mount=self.mount.copy()
                self.settle=self.local+[2.,1.,4.]
                self.goal=self.mount-rotation(self.rot)@self.settle
                return move('link_preseat',self.goal+[0,0,26],.14,speed=70)
            return move('link_release',h.xyz,-.16,dwell=135)
        if phase=='fit_link_preseat':
            self.strategy=0
            if b.select:
                self.strategy=b.select(o,dict(task='align loaded clevis with axis during placement. Slow approach. Choose correction if jam or change in opposed loads',target=self.mount,history=getattr(self,'path',[])),[dict(strategy='hold both opposing pads and step along estimated axis'),dict(strategy='unload inner digit slightly, use outer digit and thumb as guide')])
            self.grip=rotation([.071,.0,.0])@rotation(self.rot)
            self.rot=logrot(self.grip)
            self.grip=self.grip.T
            self.goal=self.mount-rotation(self.rot)@self.settle
            self.goal+=dict(clear=np.array([-4.1,-.12,0.]),tilt=np.array([-4.35,.5,0.]),sweep=np.array([-3.9,-.45,0.]))[self.route]
            self.hole=self.goal.copy()
            return move('link_guide',self.goal+[0,0,21],.14,speed=23) 
        if phase=='fit_link_guide':
            return move('link_seat',self.goal+[0,0,8],.14,speed=11,dwell=60)
        if phase=='fit_link_seat' and status=='achieved':
            return move('link_down',self.goal+[0,0,1],.14,speed=7,dwell=145)
        if phase in ('fit_link_seat','fit_link_down'):
            from retention import opposition
            delta=h.xyz-self.goal
            self.trials.append(dict(ms=o.ms,err=delta,flex=h.flex,pads=h.load,rot=logrot(h.R),status=status))
            if not opposition(h) and (self.was_loaded or max(h.load)>0 or np.ptp(h.flex)<.025):
                return move('link_release',h.xyz,-.16,dwell=135)
            if phase=='fit_link_down' and norm(delta-[0,0,3.5])<1.5 and opposition(h):
                self.contact=h.xyz.copy()
                return move('link_hold',h.xyz,.14,speed=10,dwell=1800)
            if norm(delta)<1.8 and self.adjust<5:
                return move('link_check',h.xyz,.14,dwell=260)
            self.adjust+=1
            if self.adjust in (2,5) and b.select:
                strategies=[dict(method='ease out, pitch palm up to unload bench'),dict(method='roll about link, shift thumb contact toward free end')]
                self.strategy=b.select(o,dict(task='guide yoke onto clevis, resolve wrist collision and axis error during placement',recent=self.trials[-4:],target=self.mount,features=o.search.motors),strategies)
            if self.adjust>6:
                return move('link_reseat',h.xyz+[0,0,26],.14,speed=44)
            return move('link_unload',h.xyz+[0,0,min(22,4+norm(delta))],.14,speed=55)
        if phase=='fit_link_unload':
            # Rotate about the part rather than dragging its bore.
            self.rot=logrot(rotation([0,.011*self.adjust,.005*getattr(self,'strategy',0)])@self.grip.T)
            self.goal=self.mount-rotation(self.rot)@self.settle
            self.goal=self.hole+np.array([(-1)**self.adjust*.6,.35*(-1)**self.strategy,0])
            return move('link_down',self.goal,.14,speed=20)
        if phase=='fit_link_reseat':
            return move('link_release',h.xyz,-.15,dwell=170)
        if phase=='fit_link_release':
            return move('link_scan',h.xyz+[-95,-64,118],-.16,rot=logrot(h.R))
        if phase=='fit_link_scan':
            self.opt+=1
            self.rot=self.pick_rot
            if self.opt>1 and h.xyz[1]>321 and norm(self.link-h.xyz)>145:
                return move('link_out',[232.,h.xyz[1],max(h.xyz[2],1000)],-.15)
            if len(o.search.white)>7:
                self.extra=max(0,self.extra-5)
                self.pitch=0
                self.pick_rot=logrot(rotation([.2,0,0])@rotation([0,0,self.yaw]))
                self.rot=self.pick_rot
                q=o.search.white[np.linalg.norm(o.search.white-self.link,axis=1)<72]
                if len(q)>7:
                    self.link=q.mean(0)-[0,0,12.5]
                    self.pick_center=self.link-self.face[:,2]*72
                    return move('link_hover',self.link+[-8,-34,125],-.15)
            return move('link_scan',h.xyz,rot=logrot(h.R),head=(.2,1.05 if self.opt%2 else .84),dwell=340)
        if phase=='fit_link_hold':
            self.rot=logrot(h.R)
            self.path=getattr(self,'path',[])+self.trials
            if self.route=='tilt':
                return move('link_relax',h.xyz,-.06,speed=16,dwell=150)
            return move('link_open',h.xyz,-.18,speed=18,dwell=170)
        if phase=='fit_link_relax':
            return move('link_open',h.xyz,-.18,speed=18,dwell=150)
        if phase=='fit_link_open':
            return move('link_retreat',h.xyz+h.R@[0,0,(-1 if self.route=='sweep' else 1)*3]+[-65,0,9],-.18,speed=70)
        if phase=='fit_link_retreat':
            return move('link_view',h.xyz+[-98,50,151],-.18,rot=logrot(rotation([0,-.43,0])))
        if phase=='fit_link_view' or hasattr(self,'post'):
            if not hasattr(self,'post'):
                from post import Post
                self.post=Post(self.mount,self.faces)
                b.evidence['link']=dict(ms=o.ms,observation=dict(released=h.load,seat=self.mount))
                b.stage='pad'
            return self.post.step(b,o,status)
        if phase=='fit_link_check':
            return move('link_down',self.goal,.14,speed=12,dwell=170)
        raise ValueError(phase)

    def remember(self,o):
        if 'pad_face' in o.points:self.faces.append(o.points['pad_face'])
