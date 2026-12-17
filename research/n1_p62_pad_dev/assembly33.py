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

def cap_estimate(o,bore,q):
    from handle import BASIS
    w=o.search.roof
    u=w.rays@BASIS
    top=bore+rotation([q,0,0])@[0.,-11.7,76.]
    valid=u[:,2]<-.15
    u=u[valid]
    cloud=w.origin+u*((top[2]-w.origin[2])/u[:,2])[:,None]
    cloud=cloud[(np.abs(cloud[:,0]-top[0])<13.5)&(np.abs(cloud[:,1]-top[1])<15.)]
    if len(cloud)<55:return None
    width=np.ptp(cloud,axis=0)
    if width[0]<10 or width[1]<8:return None
    return .5*(np.percentile(cloud,2,axis=0)+np.percentile(cloud,98,axis=0))
    
class Fit:
    def __init__(self):
        self.called=False
        self.rod=[]
        self.edges=[]
        self.released=False
        self.opt=0
        self.views=iter([(.50,.81),(.50,1.17),(.33,.93),(.51,.62)])
        self.motor=self.seat=None
        self.rot=logrot(rotation([0,-.26,0])@rotation([0,0,.57]))
    def step(self,b,o,status):
        h=o.hands['left']
        self.remember(o)
        phase=b.phase
        if phase.startswith(('fit_fast_','fit_tool_','fit_rescue_')):
            if not hasattr(self,'hardware'):
                from fastener import Fastener
                self.hardware=Fastener(self.deck)
            return self.hardware.step(b,o,status)
        def move(name,p,f=-.15,rot=None,speed=145,dwell=80,head=(.51,.94)):
            plan=b.move(o,'fit_'+name,p,grip=f,side='left',rot=self.rot if rot is None else rot,speed=speed,dwell=dwell,aux={'head':list(head)},watch='')
            if name.startswith('link_pin'):
                plan.goal.aux['opposition']=[self.twist,0.]
                plan.goal.grip[:]=self.pre if name in ('link_pinabove','link_pinlower','link_pinopen','link_pinapproach','link_pinoutside') else self.squeeze
            if name.startswith('link_pinpad') and hasattr(self,'bend'):
                plan.goal.aux['product']=[0.,self.bend,0.,0.]
            return plan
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
        if phase.startswith('fit_link'):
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
            hint=(b.evidence.get('remove') or b.development_context['remove'])['observation']['link']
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
                self.option=b.select(o,dict(task='seat printed clevis on drive, avoid adjacent loose finger before pinning',link=self.link,axis=self.yaw,motor=self.seat,observed_support=o.search.motors),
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
                self.strategy=b.select(o,dict(task='align loaded clevis with axis before cross pin. Slow approach. Choose correction if jam or change in opposed loads',target=self.mount,history=getattr(self,'path',[])),[dict(strategy='hold both opposing pads and step along estimated axis'),dict(strategy='unload inner digit slightly, use outer digit and thumb as guide')])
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
                self.strategy=b.select(o,dict(task='guide yoke onto clevis, resolve wrist collision and axis error before pin',recent=self.trials[-4:],target=self.mount,features=o.search.motors),strategies)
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
        if phase=='fit_link_view':
            self.pin=self.rod_pose()
            if self.pin is None:
                return move('link_view',h.xyz,rot=logrot(h.R),head=(.51,1.1),dwell=380)
            b.stage='pin'
            if not getattr(self,'edges',[]):
                return move('link_view',h.xyz,rot=logrot(h.R),head=(.52,1.18),dwell=340)
            self.edge_x=o.search.lip or np.median(self.edges)
            self.tries=0
            self.strategy=0
            if b.select:
                self.strategy=b.select(o,dict(task='Pin rolls away from direct grasp. Use a flat nail to translate it axially to a partial overhang for pickup. Avoid tipping. Preserve the link. Choose a stop margin for the pin center.',axis=self.pin,seat=self.mount,edge=self.edge_x,history=self.path[-5:],lane=self.route),[dict(method='leave 5 mm supported beyond balance point'),dict(method='leave 8 mm past balance point then review')])
            self.twist=0.
            self.estimate=self.pin.copy()
            self.pre=self.squeeze=[.09,.09,.09]
            self.rot=np.zeros(3)
            self.clear=self.pin+[-99,105,34]
            return move('link_pintravel',self.clear+[0,0,94])
        if phase=='fit_link_pintravel':
            return move('link_pinstart',self.clear,speed=96)
        if phase=='fit_link_pinstart':
            return move('link_pinclear',self.clear+[0,-226,0],speed=100)
        if phase=='fit_link_pinclear':
            return move('link_pinsurvey',h.xyz+[0,5,116])
        if phase=='fit_link_pinsurvey':
            self.heading=0.
            self.tries=1
            return self.push_pin(h,move)
        if phase=='fit_link_pinsight':
            if status!='achieved':
                self.tries+=1
                return self.push_pin(h,move)
            return move('link_pindock',self.dock,speed=90)
        if phase=='fit_link_pindock':
            if status!='achieved' or norm(h.xyz-self.dock)>3:
                self.tries+=1
                return self.push_pin(h,move)
            goal=self.dock.copy()
            goal[0]=self.edge_x+3.8+.8*self.strategy+13.5-self.blade[0]
            self.stop=goal
            return move('link_pinpush',goal,speed=45,dwell=120)
        if phase=='fit_link_pinpush':
            self.estimate=h.xyz+self.blade-[13.5,0,0]
            self.estimate[2]=self.pin[2]
            return move('link_pinrise',h.xyz+[10,0,87],speed=86)
        if phase=='fit_link_pinrise':
            self.rot=np.zeros(3)
            self.pre=self.squeeze=[-.19]*3
            return move('link_pinsee',self.estimate+[0,0,115],speed=125)
        if phase=='fit_link_pinsee':
            measure=self.project(o,self.estimate)
            if measure is None:
                self.estimate[0]=min(self.estimate[0]+30,self.pin[0])
                return move('link_pinsee',self.estimate+[0,0,100],dwell=210)
            self.pin,self.heading=measure
            self.tries+=1
            if self.pin[0]>self.edge_x+12:
                return self.push_pin(h,move)
            self.bias=0
            if b.select:
                self.bias=b.select(o,dict(task='Pin horizontal, held up by bench. Pinch exposed end, index below, thumb above. Prevent rolling or dropping when lifting. Choose grip. Follow with a short probe.',edge=self.edge_x,pin=self.pin,yaw=self.heading,recent=self.path[-3:],lane=self.route),[dict(method='keep pads centered, firm preload'),dict(method='increase preload and lower index approach slightly')])
            return self.pick_pin(h,move)
        if phase=='fit_link_pinabove':
            if status!='achieved':
                self.tries+=1
                if self.tries>6:
                    self.rot=np.zeros(3)
                    return move('link_pinsee',self.pin+[0,0,106],dwell=240)
                return self.pick_pin(h,move)
            return move('link_pinoutside',self.pick+[-43,0,0],speed=76,dwell=190)
        if phase=='fit_link_pinoutside':
            return move('link_pinapproach',self.pick+[-5,0,0],speed=48)
        if phase=='fit_link_pinapproach':
            return move('link_pinlower',self.pick,speed=12,dwell=240)
        if phase=='fit_link_pinlower':
            self.twist=self.clamp
            self.close=self.pick.copy()
            self.close[2]+=.48
            return move('link_pinclose',self.close,.225,speed=8,dwell=420)
        if phase=='fit_link_pinclose':
            self.grip_time=o.ms
            return move('link_pinlift',h.xyz+[0,0,8],.225,speed=16,dwell=130)
        if phase=='fit_link_pinlift':
            from retention import opposition
            if abs(h.flex[0]-self.squeeze[0])>.00085 or abs(h.flex[2]-self.squeeze[2])>.00085 or np.max(h.load)>.1:
                return move('link_pinup',h.xyz+[0,0,53],.225,speed=36,dwell=280)
            self.tries+=1
            self.twist=.068
            return move('link_pinopen',h.xyz+[-18,0,0],-.095,dwell=140)
        if phase=='fit_link_pinopen':
            return self.pick_pin(h,move)
        if phase=='fit_link_pinup':
            from retention import opposition
            if not opposition(h) and (np.max(h.load)>.1 or abs(h.flex[2]-self.squeeze[2])<.002):
                self.twist=.068
                return move('link_pinopen',h.xyz+[-22,0,0])
            self.bore=self.mount+[0,0,43]
            self.route_index=0
            self.feed=0
            self.path.append(dict(ms=o.ms,load=h.load,flex=h.flex,xyz=h.xyz))
            if b.select:
                self.route_index=b.select(o,dict(task='Carry a thin horizontal pin by its rear end to an X-axis hole. Check declining grip, protect the link. Choose approach and jam recovery before slow insertion.',hole=self.bore,grasp_at=self.pin,recent=self.path[-4:],lane=self.route),[dict(method='maintain grip, approach above hole, retreat on jam'),dict(method='increase thumb preload slightly then approach, re-angle on jam')])
            self.twist=self.clamp+.002*self.route_index
            self.rot=np.array([0,-1.56,0])
            # The palm travels behind the engaged tip. Slide the back of
            # the hand into the corridor first so it can sweep a loose part.
            self.home=self.bore+[-61,116,54]
            return move('link_pincarry',self.home,speed=142)
        if phase=='fit_link_pincarry':
            return move('link_pinpass',self.home-[0,0,36],speed=82)
        if phase=='fit_link_pinpass':
            return move('link_pinbrush',self.home-[0,138,36],speed=99)
        if phase=='fit_link_pinbrush':
            return move('link_pinfree',h.xyz+[-5,23,8],speed=85,dwell=90)
        if phase=='fit_link_pinfree':
            self.rot=logrot(rotation([0,0,.024])@rotation([0,-1.617,0]))
            self.attempts=[]
            self.feed=0
            self.depth=-54.
            self.adjustment=np.array([0,-4.8,17.25])
            return move('link_pinpair',self.bore+[self.depth,-3.8,17.45],speed=62,dwell=100)
        if phase=='fit_link_pinpair':
            self.depth=-51.
            self.first=self.bore+[self.depth,0,0]+self.adjustment
            return move('link_pinprobe',self.first,speed=12,dwell=115)
        if phase=='fit_link_pinprobe':
            error=self.first-h.xyz
            self.attempts.append(dict(ms=o.ms,error=error,flex=h.flex,load=h.load,goal=self.first))
            if status!='achieved' or norm(error)>1.1:
                self.feed+=1
                if self.feed in (3,) and b.select:
                    self.guide=b.select(o,dict(task='Pin on opposing finger sides. Resolve a blocked fit using wrist tracking error, force, and recent attempts. Keep motor and link aligned.',bore=self.bore,recent=self.attempts[-5:]),[dict(method='micro retract, adjust up and search'),dict(method='micro retract, adjust down and yaw slightly')])
                return move('link_pinback',h.xyz+[-1.9,0,0],speed=9,dwell=100)
            if self.depth>=-36.:
                self.thrust=0
                if b.select:
                    self.thrust=b.select(o,dict(task='Rear pin end gripped, probe advanced past first ear. Release side pinch before housing strikes drive. Choose final axial finger push. Avoid shifting motor or link.',bore=self.bore,observed=self.attempts[-4:],lane=self.route),[dict(method='unload opposed pads slowly, pull straight out, push in 1 mm steps'),dict(method='slight down release and use 0.6 mm steps')])
                self.twist=.043
                self.back=h.xyz.copy()
                return move('link_pinrelax',h.xyz-[0,0,1.36+.18*self.thrust],speed=7,dwell=265)
            self.depth=min(-32,self.depth+1.7)
            self.first=self.bore+[self.depth,0,0]+self.adjustment
            return move('link_pinprobe',self.first,speed=8,dwell=115)
        if phase=='fit_link_pinback':
            turn=getattr(self,'guide',0)
            self.adjustment[1:]+=np.array([(-1)**self.feed*.34,.28*(-1)**turn if self.feed%3 else -.55])
            self.depth=min(-34.,max(self.depth-.36,h.xyz[0]-self.bore[0]+1.8))
            self.first=self.bore+[self.depth,0,0]+self.adjustment
            return move('link_pinprobe',self.first,speed=7,dwell=115)
        if phase=='fit_link_pinrelax':
            return move('link_pindisengage',h.xyz+[-27,0,-.35],speed=26,dwell=180)
        if phase=='fit_link_pindisengage':
            self.twist=0.
            self.rot=logrot(rotation([0,0,-.075])@rotation([0,-np.pi/2,0]))
            self.pre=self.squeeze=[-.24,.315,.24]
            self.face_offset=np.array([21.55,-36.25,-28.])
            self.seated=self.bore-self.face_offset-[13.5,0.,0.]
            self.advance=14.
            self.push_history=[]
            return move('link_pinready',self.seated-[self.advance,0,0],speed=63,dwell=200)
        if phase in ('fit_link_pinready','fit_link_pinpress'):
            self.push_history.append(dict(ms=o.ms,pads=h.load,pos=h.xyz,flex=h.flex,status=status))
            # Use tangential traction on the trailing pin face to guide
            # the unsupported end into the opposite ear.
            step=.73 if self.advance>9 else .48
            if self.thrust:step*=.92
            if h.load[0]>.36:step*=.72
            self.advance=max(0.,self.advance-step)
            dy=(1.4 if self.route=='clear' else 2.4)*np.clip((10.5-self.advance)/4.,0.,1.)
            dz=.65*np.clip((11.5-self.advance)/2,0.,1.)-.36*np.clip((7.6-self.advance)/2.,0.,1.)
            if self.advance<.01:
                return move('link_pinfinish',self.seated+[.23,dy,dz-1.45],speed=7,dwell=430)
            return move('link_pinpress',self.seated-[self.advance,-dy,-dz],speed=6,dwell=112)
        if phase=='fit_link_pinfinish':
            return move('link_pinfreehand',h.xyz-[42,0,0],speed=47,dwell=180)
        if phase=='fit_link_pinfreehand':
            return move('link_pinreview',h.xyz+[-115,60,126],speed=146)
        if phase=='fit_link_pinreview':
            # Recheck the assembled column and the absence of a loose pin
            # before handling the bent sensing insert.
            q=o.search.clevis-self.mount
            support=q[(np.abs(q[:,0])<20)&(np.abs(q[:,1])<29)&(q[:,2]>36)]
            visible=len(support)>=9 and np.ptp(support[:,2])>=35
            if visible and getattr(b,'program_pad',False):
                b.stage='pad'
                self.pre=self.squeeze=[-.15]*3
                self.twist=self.bend=0.
                self.rot=logrot(h.R)
                return move('link_pinpadprogram',h.xyz,dwell=240)
            if not visible or not o.search.patches:
                self.opt+=1
                return move('link_pinreview',h.xyz,head=(.52,1.09) if self.opt%2==0 else (.46,.94),dwell=370)
            self.patch=min(o.search.patches,key=lambda c:norm(c-self.mount))
            self.passes=0
            b.stage='pad'
            if b.select:
                self.passes=b.select(o,dict(task='Move from the released pin to L pad, grip its raised lip. Avoid contact with seated drive.',observed_pad=self.patch,mount=self.mount,release=self.push_history[-4:]),[dict(method='grip across short upstanding lip'),dict(method='bias toward one corner and descend slowly')])
            self.pre=self.squeeze=[.07,.29,.085]
            self.twist=.65
            self.rot=np.array([.03,-.37,-.15])
            return move('link_pinpadroute',self.patch+[-106,-56,105],speed=127)
        if phase=='fit_link_pinpadroute':
            return self.pad_pick(h,move)
        if phase=='fit_link_pinpadabove':
            if status!='achieved':
                self.passes+=1
                self.rot=np.array([0,-.16,-.28])
                return move('link_pinpadroute',self.patch+[-90,-58,102+self.passes])
            return move('link_pinpaddown',self.tab,speed=82,dwell=160)
        if phase=='fit_link_pinpaddown':
            if norm(h.xyz-self.tab)>12:
                self.passes+=1
                return move('link_pinpadroute',self.patch+[-90,-71,127+self.passes])
            self.squeeze=self.hold
            return move('link_pinpadclose',self.tab,speed=22,dwell=210)
        if phase=='fit_link_pinpadclose':
            return move('link_pinpadlift',h.xyz+[0,0,28],speed=54,dwell=140)
        if phase=='fit_link_pinpadlift':
            if min(h.load[0],h.load[2])>.1:
                return move('link_pinpadcheck',h.xyz+[0,0,109],speed=88,dwell=240)
            self.squeeze=self.pre
            return move('link_pinpadopen',h.xyz+[0,0,60],speed=94)
        if phase=='fit_link_pinpadopen':
            self.passes+=1
            if o.search.patches:self.patch=min(o.search.patches,key=lambda c:norm(c-self.patch))
            return self.pad_pick(h,move)
        if phase=='fit_link_pinpadcheck':
            self.aim=self.mount+[0.,-17.3314,99.4494]
            self.look=(.518,.76)
            self.look=(.52,1.09)
            self.bench=np.array([self.edge_x,self.patch[1]-67.,self.patch[2]])
            self.rot=np.array([.0,-.08,.75])
            return move('link_pinpadscan',self.bench+[68,1,128],speed=133,head=self.look,dwell=220)
        if getattr(b,'program_pad',False) and phase.startswith('fit_link_pinpad'):
            if phase=='fit_link_pinpadprogram':
                self.bend=.15
                b.stage='bend'
                return move('link_pinpadbend',h.xyz,dwell=450)
            if phase=='fit_link_pinpadbend':
                self.bend=0.
                b.stage='straighten'
                return move('link_pinpadstraight',h.xyz,dwell=450)
            if phase=='fit_link_pinpadstraight' or phase.startswith('fit_link_pinpadshoe'):
                return self.foot(b,o,h,move,status)
        if phase.startswith('fit_link_pinpad') and hasattr(self,'aim'):
            p=o.search.teal
            near=p[np.linalg.norm(p-h.xyz,axis=1)<62]
            print('held',len(near),((near-h.xyz)@h.R).round(1).tolist()[:8])
            if phase=='fit_link_pinpadscan':
                self.placement=0
                if b.select:
                    self.placement=b.select(o,dict(task='Cannot roll wrist past door. Deposit flat free end beyond bench for side grip and let lip swing down. Choose margin.',target=self.bench,visible_points=len(near),lane=self.route),[dict(strategy='leave 5 mm center support'),dict(strategy='leave 7 mm support for stability')])
                self.parking=self.bench+[5+2*self.placement,0,0]
                self.rot=np.array([0.,0.,(1.82 if self.route=='tilt' else 2.26)])
                self.offset=np.array([-19.,-.5,-20.])+rotation([0,0,-self.twist])@[0.,16.,-5.]
                self.spot=self.parking-rotation(self.rot)@self.offset
                return move('link_pinpadturn',self.spot+[0,0,67],speed=90,head=self.look,dwell=200)
            if phase=='fit_link_pinpadturn':
                if status!='achieved':
                    self.rot[2]=max(.65,self.rot[2]-.28)
                    self.spot=self.parking-rotation(self.rot)@self.offset
                    return move('link_pinpadturn',self.spot+[0,0,62],speed=74,head=self.look,dwell=210)
                return move('link_pinpadpark',self.spot+[0,0,1],speed=47,head=self.look,dwell=185)
            if phase=='fit_link_pinpadpark':
                self.squeeze=[.064,.312,.075]
                return move('link_pinpadloose',h.xyz,speed=33,head=self.look,dwell=216)
            if phase=='fit_link_pinpadloose':
                return move('link_pinpadwatch',h.xyz+[0,0,80],speed=82,head=self.look,dwell=280)
            if phase=='fit_link_pinpadwatch':
                self.theta=self.rot[2]-self.twist
                self.pred=self.spot+rotation(self.rot)@np.array([-19.,-.5,-20.])+rotation([0,0,self.theta])@[0.,16.,-5.]
                self.rot=np.array([0.,0.,.08])
                self.twist=-.74
                self.squeeze=[.31,.014,.014]
                plan=move('link_pinpadreview',self.pred+[0,0,56],speed=119,head=self.look,dwell=420)
                return plan
            if phase=='fit_link_pinpadreview':
                from handle import BASIS
                w=o.search.tab
                u=w.rays@BASIS
                pts=w.origin+u*((self.pred[2]+2.5-w.origin[2])/u[:,2])[:,None]
                pts=pts[np.linalg.norm(pts-self.pred,axis=1)<22]
                print('rimscan',len(pts),self.pred,pts[:5])
                if len(pts)>20:
                    D=pts[:,:2]
                    _,V=np.linalg.eigh(np.cov(D.T))
                    direction=V[:,1]*np.sign(-V[0,1])
                    ang=np.arctan2(-direction[0],direction[1])
                    if abs(ang-self.theta)<.22:self.theta=ang
                    T=rotation([0.,0.,self.theta])[:2,:2]
                    z=D@T
                    print('extents',np.ptp(z,axis=0),self.theta)
                    if np.all(np.ptp(z,axis=0)>[13.,25.]): self.pred[:2]=(z.min(0)+z.max(0))*.5@T.T
                self.fall=b.select(o,dict(task='Pinch sides of overhanging 5mm plate with nail corners. Lift gently for gravity swing, lip down. Choose pressure.',plate=self.pred,theta=self.theta,visible=len(pts),lane=self.route),[dict(method='lift with a light grip then relax if stuck'),dict(method='grip firmly first then gradually unload')]) if b.select else 0
                U=rotation([0.,0.,self.theta-np.pi/2])
                self.pitch=.51 if self.route=='tilt' else .39
                F=U@rotation([0,-self.pitch,0])@rotation([.148 if self.route=="tilt" else .131,0,0])
                self.rot=logrot(F@rotation([0,0,self.twist*.5]))
                self.grip_centre=self.pred-U@np.array([14.2,0.,-.84])
                self.nail=F@np.array([15.6,-5.06,-18.49])
                self.take=self.grip_centre-self.nail
                return move('link_pinpadside',self.take+[0,0,26],speed=72,dwell=190)
            if phase=='fit_link_pinpadside':
                return move('link_pinpadlateral',self.take,speed=35,dwell=127)
            if phase=='fit_link_pinpadlateral':
                self.squeeze=[.31,.053+.004*self.fall,.053+.004*self.fall]
                return move('link_pinpadhook',self.take,speed=11,dwell=210)
            if phase=='fit_link_pinpadhook':
                return move('link_pinpadup',h.xyz+[0,0,18],speed=33,dwell=255)
            if phase=='fit_link_pinpadup':
                return move('link_pinpadraise',h.xyz+[-23,0,71],speed=62,dwell=260)
            if phase=='fit_link_pinpadraise':
                self.squeeze=[.31,.0465,.0465]
                return move('link_pinpadpivot',h.xyz,dwell=550)
            if phase=='fit_link_pinpadpivot':
                self.tabmid=rotation([0,0,-self.twist/2])@np.array([15.6,-5.06,-18.49])
                self.suspended=0
                if b.select:
                    self.suspended=b.select(o,dict(task='A light side pinch allows pad to hang below nails. Keep clear of door while turning, choose grip for transport, then lower onto sloped link.',mount=self.aim,grip=h.load,lane=self.route),[dict(method='moderately close now, keep angle'),dict(method='let settle and increase pinch after')])
                self.squeeze=[.31,.0465,.0465]
                return move('link_pinpadsteady',h.xyz,rot=logrot(h.R),dwell=880+600*self.suspended)
            if phase=='fit_link_pinpadsteady':
                self.squeeze=[.31,.057,.057]
                return move('link_pinpadclamp',h.xyz,rot=logrot(h.R),dwell=240)
            if phase=='fit_link_pinpadclamp':
                self.rot=logrot(rotation([0,0,-1.28])@rotation([0,-.19,0]))
                return move('link_pinpadcarry',self.aim+[-123,-22,116],speed=109,dwell=150)
            if phase=='fit_link_pinpadcarry':
                # Align the pinch with the transverse axis. Keep the
                # dangling lower end in front of the housing when descending.
                self.bend=-.242
                self.alpha=-.19 if self.route=='tilt' else -.115
                self.landing=b.select(o,dict(task='Bring vertically hanging patch against inclined housing. Rotate near contact while controlling both fingertip forces. Avoid contact with housing by nails.',mount=self.aim,lane=self.route,load=h.load),[dict(method='gentle pinch and tilt'),dict(method='increase grip during tilt')]) if b.select else 0
                self.az=-np.pi/2+self.twist/2+.012
                self.rot=logrot(rotation([self.alpha,0,0])@rotation([0,0,self.az]))
                self.flexangle=.55*self.bend
                self.face=self.bore+rotation([self.flexangle,0.,0.])@[0,-17.3314,56.4494]
                self.seam=self.face+rotation([1.885+self.flexangle,0,0])@[0,13.7,.55]+[1.,0,2.35]
                self.squeeze=[.31,.057,.057]
                return move('link_pinpadover',self.seam-rotation(self.rot)@self.tabmid+[0,-19,57],speed=109,dwell=155)
            if phase=='fit_link_pinpadover':
                return move('link_pinpadfront',self.seam-rotation(self.rot)@self.tabmid+[0,-10,1],speed=48,dwell=915)
            if phase=='fit_link_pinpadfront':
                grip=.075+.01*self.landing
                self.squeeze=[.31,grip,grip]
                self.gap=7.
                return move('link_pinpadbrace',self.seam-rotation(self.rot)@self.tabmid+[0,-self.gap,0],speed=22,dwell=250)
            if phase=='fit_link_pinpadbrace':
                self.alpha+=.275 if self.route=='tilt' else .225
                self.rot=logrot(rotation([self.alpha,0,0])@rotation([0,0,self.az]))
                self.gap=1.
                return move('link_pinpadprobe',self.seam-rotation(self.rot)@self.tabmid+[0,-self.gap,0],speed=58,dwell=85)
            if phase=='fit_link_pinpadprobe':
                error=h.xyz+rotation(self.rot)@self.tabmid-self.seam
                print('seat',error,h.load,h.flex)
                self.gap-=.65
                if self.gap>=-8 and min(h.load[1],h.load[2])>.08 and norm(error+[0,self.gap+.65,0])<3:
                    return move('link_pinpadprobe',self.seam-rotation(self.rot)@self.tabmid+[0,-self.gap,0],speed=11,dwell=144)
                if min(h.load[1:])>.3 and abs(h.load[1]-h.load[2])<.5 and norm(error+[0,self.gap+.65,0])<2.:
                    self.dock=h.xyz.copy()
                    self.contact=dict(at=o.ms,loads=h.load,flex=h.flex,tcp=h.xyz)
                    return move('link_pinpadtouch',h.xyz+[0,.34,0],speed=5,dwell=208)
            if phase=='fit_link_pinpadtouch' and not getattr(self,'follow_pad',False):
                if min(h.load[1:])>.25 and norm(h.xyz-self.dock)<2.:
                    self.squeeze=[.31,-.016,-.016]
                    return move('link_pinpadrelease',h.xyz,speed=9,dwell=130)
            if phase=='fit_link_pinpadrelease':
                return move('link_pinpadwithdraw',h.xyz+[0,-2,57],speed=78,dwell=100)
            if phase=='fit_link_pinpadwithdraw':
                self.rot=np.array([-.08,0,-.79])
                return move('link_pinpadverify',h.xyz+[-123,60,15],speed=122,dwell=240)
            if phase=='fit_link_pinpadverify':
                b.stage='bend'
                self.verify_pad=o.search.teal
                self.bend=.18
                return move('link_pinpadbend',h.xyz,dwell=540)
            if phase=='fit_link_pinpadbend' and not hasattr(self,'clamped'):
                b.stage='straighten'
                self.bend=0.
                return move('link_pinpadstraight',h.xyz,dwell=465)
            if phase=='fit_link_pinpadtouch':
                if min(h.load[1:])>.25 and norm(h.xyz-self.dock)<2.:
                    self.cap=cap_estimate(o,self.bore,self.bend)
                    self.clamped=h.xyz.copy()
                    self.arc0=self.bend
                    self.press=np.mean(h.load[1:])
                    self.follow=0.
                    self.history=[]
                    b.stage='bend'
                    self.bend+=.023
                    return move('link_pinpadbend',self.clamped+[0,-1.25,.12],speed=15,dwell=58)
            if phase=='fit_link_pinpadstraight' and not hasattr(self,'clamped') or phase.startswith('fit_link_pinpadshoe'):
                return self.foot(b,o,h,move,status)
            if phase in ('fit_link_pinpadbend','fit_link_pinpadstraight'):
                roof=cap_estimate(o,self.bore,self.bend)
                force=np.mean(h.load[1:])
                drift=(h.xyz-self.clamped)[1]
                if roof is not None and self.cap is not None:
                    drift-=(roof-self.cap)[1]
                    self.follow=np.clip(self.follow-.15*drift,-2.5,2.5)
                else:drift=None
                self.history.append(dict(ms=o.ms,cmd=self.bend,cap=roof,loads=h.load,drift=drift))
                print('curve',self.bend,roof,h.load,drift,self.follow)
                if min(h.load[1:])>.12:
                    if self.bend>=.175:
                        b.stage='straighten'
                    if b.stage=='straighten' and self.bend<=.001:
                        return move('link_pinpadmodule',h.xyz,dwell=370)
                    self.bend=min(.18,self.bend+.028) if b.stage=='bend' else max(0.,self.bend-.024)
                    arc=rotation([self.bend-self.arc0,0,0])
                    ctr=self.clamped+rotation(self.rot)@self.tabmid
                    goal=self.clamped+(arc-np.eye(3))@(ctr-self.bore)
                    goal[1]+=self.follow
                    name='link_pinpadbend' if b.stage=='bend' else 'link_pinpadstraight'
                    return move(name,goal,speed=19,dwell=190 if self.bend in (0.,.18) else 63)
            return move('link_pinpadhold',h.xyz,rot=logrot(h.R),head=self.look,dwell=1050)
        if phase=='fit_link_check':
            return move('link_down',self.goal,.14,speed=12,dwell=170)
        raise ValueError(phase)

    def remember(self,o):
        if o.search.lip is not None:self.edges.append(o.search.lip)
        if o.search.rods is not None:
            self.rod.extend(o.search.rods)
    def rod_pose(self):
        if len(self.rod)<4:return None
        q=np.array(self.rod)
        candidates=[]
        for pt in q:
            pts=q[(abs(q[:,0]-pt[0])<27)&(abs(q[:,1]-pt[1])<3.5)]
            if np.ptp(pts[:,0])>14 and np.ptp(pts[:,1])<5 and len(pts)>=4:
                candidates.append(pts)
        if candidates:
            p=max(candidates,key=len)
            return np.array([.5*(min(p[:,0])+max(p[:,0])),np.median(p[:,1])+.55,np.percentile(p[:,2],90)-2])

    def pick_pin(self,h,move):
        # Pinch the exposed end along its axis. Approach from outside the
        # lip with one fingertip below the pin and the other above it.
        self.twist=.068
        self.clamp=(.215 if self.route=='clear' else .232)+self.bias*.005
        ry=-1.565+.09*(self.tries-2)
        axis=rotation([0,0,self.heading])
        R=axis@rotation([0,ry,0])
        self.rot=logrot(R)
        self.pre=self.squeeze=[.198,.27,.216]
        self.hold_offset=R@[-17.45,.95,-13.25]
        self.pick=self.pin-axis@[12.,0,0]-self.hold_offset+[0,.28 if self.route=="clear" else -.18,-.61]
        return move('link_pinabove',self.pick+[-43,0,67],speed=105)

    def push_pin(self,h,move):
        self.twist=0.
        if self.tries>4:
            self.tries=0
            self.rot=np.zeros(3)
            self.pre=self.squeeze=[-.15]*3
            return move('link_pinsurvey',self.pin+[-12,-22,103],dwell=140)
        if self.tries%2:
            self.rot=logrot(rotation([0,-.2,0])@rotation([-.08,0,0]))
            self.pre=self.squeeze=[-.24,.31,.29]
            self.blade=np.array([-31.7,-34.7,-28.17])
            dz=.7
        else:
            self.rot=logrot(rotation([0,-.2,0])@rotation([.19,0,0]))
            self.pre=self.squeeze=[.16,.307,.19]
            self.blade=np.array([-35.4,-14.58,-32.02])
            dz=.8
        self.dock=self.pin+[20,1.55+13.5*np.sin(self.heading),dz-2]-self.blade
        return move('link_pinsight',self.dock+[0,0,77+7*self.tries])

    def project(self,o,center):
        from handle import BASIS
        gold=o.search.gold
        v=gold.rays@BASIS
        v=v[v[:,2]<-.12]
        p=gold.origin+v*((center[2]-gold.origin[2])/v[:,2,None])
        p=p[np.linalg.norm(p-center,axis=1)<65]
        if len(p)<5:return None
        a=np.median(p,axis=0)
        q=p[np.linalg.norm(p-a,axis=1)<17]
        if len(q)<5:return None
        _,_,axes=np.linalg.svd(q[:,:2]-q[:,:2].mean(0),full_matrices=False)
        u=axes[0]*np.sign(axes[0,0])
        if np.ptp(q[:,:2]@u)<10:return None
        return (q.min(0)+q.max(0))*.5,np.arctan2(u[1],u[0])

    def pad_pick(self,h,move):
        self.twist=.72
        self.rot=logrot(rotation([0,0,-.13])@rotation([0,-.135,0])@rotation([.048,0,0]))
        self.pre=self.squeeze=[.082,.312,.092]
        self.hold=[.174,.312,.18]
        self.tab=self.patch+[18,-18.5+.55*self.passes,24.5]
        return move('link_pinpadabove',self.tab+[0,-24,56],speed=130)

    def foot(self,b,o,h,move,status):
        phase=b.phase.rsplit('shoe',1)[-1]
        head=(.22,.76)
        if o.search.deck is not None:self.deck=o.search.deck.copy()
        if phase.startswith('fit_'):
            b.stage='f2'
            self.base_mode=b.select(o,dict(task='Module driven then straightened. Transfer foot around door to palm. Keep the entire upright column supported by pinching mounting flange. Check for slip after a short lift.',seat=self.mount,cap=cap_estimate(o,self.bore,0.),lane=self.route),[dict(method='lateral reach at outside flange'),dict(method='move pinch toward center to minimize torque')]) if b.select else 0
            self.twist=.74
            self.squeeze=[-.213,-.25,-.213]
            self.rot=logrot(rotation([0,0,-.292 if self.route=="tilt" else -.23])@rotation([0,-1.09 if self.route=="tilt" else -.99,0])@rotation([0,0,.37]))
            self.footpinch=self.mount+[-6.6+1.*self.base_mode,9.28 if self.route=="tilt" else 8.1,30.3]
            return move('link_pinpadshoeout',self.footpinch+[-40,0,117],speed=104,dwell=198,head=head)
        if phase=='out':
            return move('link_pinpadshoelow',self.footpinch+[-3,-4,53],speed=73,head=head)
        if phase=='low':
            return move('link_pinpadshoein',self.footpinch,speed=59,dwell=118,head=head)
        if phase=='in':
            self.squeeze=[-.006,-.25,-.006]
            return move('link_pinpadshoegrip',self.footpinch,speed=23,dwell=260,head=head)
        if phase=='grip':
            return move('link_pinpadshoeup',h.xyz+[0,0,16],speed=53,dwell=90,head=head)
        if phase=='up' and min(h.load[0],h.load[2])>.25:
            return move('link_pinpadshoelift',h.xyz+[0,0,108],speed=85,dwell=260,head=head)
        if phase=='lift':
            self.anchor=h.xyz.copy()
            self.tcp_to_foot=h.R.T@(self.mount-self.footpinch)
            self.bypass=b.select(o,dict(task='Transfer upright finger assembly to the palm. Assess retention; choose route around the end of the gate. Avoid collisions and pause for finger slip.',palm=getattr(self,'deck',None),grip=h.load,lane=self.route),[dict(method='clear door frame laterally then proceed'),dict(method='raise slightly for clearance')]) if b.select else 0
            self.fly=self.anchor[2]+24*self.bypass
            self.way=self.edge_x-38. if self.route=='tilt' else self.edge_x-6.
            return move('link_pinpadshoecarry',[self.way,h.xyz[1]+10,self.fly],speed=133,dwell=45,head=head)
        if phase=='carry':
            if status!='achieved':
                self.way=max(self.way,h.xyz[0]-61)
                self.rot=logrot(rotation([0,.16,0])@rotation(self.rot))
            return move('link_pinpadshoegate',[self.way,self.mount[1]-247,self.fly],speed=139,dwell=60,head=(0.,.76))
        if phase=='gate' and hasattr(self,'deck'):
            self.final=self.deck+[28,36,0]-rotation(self.rot)@self.tcp_to_foot
            self.final+=[6,-3.6,4.5]
            return move('link_pinpadshoeacross',[self.way+110,self.final[1]+91,self.fly],speed=139,dwell=110,head=(0.,.76))
        if phase=='across':
            return move('link_pinpadshoeover',self.final+[0,0,38],speed=144,dwell=87,head=(0.,.76))
        if phase=='over' and status=='achieved':
            return move('link_pinpadshoeseat',self.final,speed=44,dwell=320,head=(0.,.76))
        if phase=='seat':
            self.squeeze=[-.211,-.25,-.211]
            return move('link_pinpadshoelet',h.xyz,speed=35,dwell=220,head=(0.,.76))
        if phase=='let':
            return move('link_pinpadshoecheck',h.xyz+[-12,-7,117],speed=99,dwell=290,head=(0.,.76))
        if phase=='check' or phase.startswith('digit'):
            from digits33 import digit
            return digit(self,b,o,phase,status)
        return move('link_pinpadshoehold' ,h.xyz,rot=logrot(h.R),head=head,dwell=965)
