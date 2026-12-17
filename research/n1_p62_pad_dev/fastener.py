"""Screw rack search using only head RGB-D samples on the work surface."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def visible(xyz,masks,out):
    from driver import cap
    cap(xyz,masks,out)
    x,y,z=xyz.transpose(2,0,1)
    near=(y>595)&(y<780)&(x>245)&(x<710)
    tops=(abs(z-790.49)<.18)|(abs(z-789.19)<.18)
    q=xyz[near&tops]
    if len(q):
        out['rack_heads']=q
    base=out.get('palm_face')
    if base is None:return
    X,Y,H=(xyz-base).transpose(2,0,1)
    flank=xyz[(abs(X)<28)&(abs(Y+36)<23)&(abs(H-5)<.30)]
    if len(flank)>5 and np.ptp(flank[:,1])>25:
        out['thumb_on_palm']=np.median(flank,0)

def row_center(q,remaining=3):
    # Six fasteners on 34 mm centers. Require several concurrent heads and
    # reject competing hypotheses before extrapolating across a hidden one.
    if len(q)<3:return
    best=None
    for pt in q:
        delta=(q[:,0]-pt[0])/34
        group=np.rint(delta)
        mask=(abs(delta-group)<.13)&(abs(q[:,1]-pt[1])<4)&(abs(group)<6)
        n=len(set(group[mask]))
        if n<remaining or np.ptp(group[mask])>5:continue
        if remaining<3 and (mask.sum()<5 or np.ptp(group[mask])>=remaining):continue
        origin=q[mask,:2].copy()
        origin[:,0]-=34*(group[mask]-max(group[mask]))
        m=origin.mean(0)
        merit=(n,len(origin),-norm(origin-m))
        if best is None or merit>best[0]:best=(merit,np.array([*m,780.]))
    return None if best is None else best[1]

class Fastener:
    def __init__(self,base):
        self.base=base
        self.seen=[]
        self.scan=0
    def step(self,b,o,status):
        h=o.hands['left']
        p=b.phase
        if p.startswith('fit_fast_payload_') or p=='fit_fast_isolate_finish_view':
            from payload import present
            return present(self,b,o,status)
        if getattr(self,'final_plate',False) and (p=='fit_tool_f1_hold_rest' or p.startswith('fit_fast_isolate_finish_')):
            from restack import upper
            return upper(self,b,o,status)
        if p=='fit_rescue_caseout' and status=='achieved':
            self.second=False
            self.scan=0
            self.seen=[]
            if o.search.deck is not None:self.base=o.search.deck.copy()
            b.stage='seat0'
            return b.move(o,'fit_fast_return',h.xyz+[-119.,100.,7.],side='left',rot=[0,-.69,.07],grip=-.158,speed=131,dwell=125,aux={'head':[.43,.92],'opposition':[.05,0.]},watch='')
        if p.startswith('fit_fast_isolate') or p=='fit_fast_return' and b.stage=='seat1' and not getattr(self,'isolated',False):
            from isolate33 import isolate
            return isolate(self,b,o,status)
        if p=='fit_fast_return':
            if getattr(self,'verify_third',False):
                print('third crown check',o.points.get('crown'),o.search.deck)
                self.third_confirmed=any(norm(v-self.base-[-47.5,22.,10.5])<4. for v in o.points.get('crown',[]))
                self.verify_third=False
            return b.move(o,'fit_fast_gate',[260.,385.,1020.],side='left',rot=[0,-.75,0.],grip=-.158,speed=138,dwell=106,aux={'head':[.51,.90]},watch='')
        if p=='fit_fast_check' and b.stage=='seat2':
            self.seen=[]
            self.scan=0
            b.stage='seat3'
            return b.move(o,'fit_fast_return',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],grip=-.16,speed=140,dwell=128,aux={'head':[.5,.91]},watch='')
        if p=='fit_fast_check' and b.stage=='seat3':
            from paired33 import run
            self.final_plate=True
            return run(self,b,o,status)
        if p=='fit_fast_check' and b.stage=='seat0':
            print('fastener pixels',o.points.get('crown'),o.search.deck)
            if not any(norm(v-self.base-[-47.5,22.,10.5])<3. for v in o.points.get('crown',[])):
                self.verify_third=True
            self.scan=0
            self.seen=[]
            b.stage='seat1'
            return b.move(o,'fit_fast_return',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],grip=-.16,speed=140,dwell=110,aux={'head':[.5,.91]},watch='')
        if p.startswith('fit_fast_plate_') or p=='fit_tool_f1_hold_rest':
            from plate33 import transfer
            return transfer(self,b,o,status)
        if p.startswith('fit_tool_f1_') or p=='fit_fast_check' and b.stage=='seat1':
            from paired33 import run
            return run(self,b,o,status)
        if p=='fit_tool_pair_next_free' or p.startswith('fit_rescue_'):
            from upright33 import step
            return step(self,b,o,status)
        if p=='fit_fast_unwind_clear' or p.startswith('fit_tool_pair_next'):
            from next_driver import drive
            return drive(self,b,o,status)
        if (p=='fit_fast_turn' and getattr(self,'second',False)) or p.startswith('fit_fast_unwind'):
            from overhand import approach
            return approach(self,b,o,status)
        if p=='fit_tool_pair_park' and status=='achieved':
            self.second=True
            self.seen=[]
            self.scan=0
            if not hasattr(self,'cap'):self.cap=self.driver.driver+[0.,0.,50.]
            del self.driver
            b.stage='seat5'
        if p=='fit_fast_check' and getattr(self,'second',False):
            return Request('blocked','inspect second placement',(p,status))
        if p=='fit_fast_check' or hasattr(self,'driver'):
            if not hasattr(self,'driver'):
                from driver import Driver
                self.driver=Driver(self.base)
            return self.driver.step(b,o,status)
        if 'rack_heads' in o.points:self.seen.extend(o.points['rack_heads'])
        def move(name,x,rot=None,f=(-.16,-.16,-.16),speed=149,dwell=85,head=(.51,.88),yaw=.05):
            a=b.move(o,'fit_fast_'+name,x,side='left',grip=f[0],rot=logrot(h.R) if rot is None else rot,speed=speed,dwell=dwell,aux={'head':list(head),'opposition':[yaw,0.]},watch='')
            a.goal.grip[:]=f
            if b.stage in ('seat0','seat1') and name in ('above','install','open_tip','check'):
                a.goal.grip[1]=.308 if b.stage=='seat1' else -.17
                if b.stage=='seat1':a.goal.aux['product']=[.23,0.,-.245,0.]
            return a
        def stop(why):
            b.reason=why
            return Request('blocked',why,(p,status))
        if p=='fit_tool_pair_park':
            return move('escape',h.xyz+[-121,101,144],[0,-.3,0])
        if p=='fit_fast_escape':
            return move('gate',self.base+[-302.,433.,145.],[0,-.75,0])
        if p=='fit_fast_gate':
            return move('view',[295.,564.,1067.],[0,-1.25,0],head=(.51,.90))
        if p=='fit_mount_inspect':
            if 'thumb_on_palm' not in o.points:return stop('inspect flange with head unoccluded')
            b.stage='seat4'
            self.anchor=h.xyz.copy()
            return move('park',h.xyz+[0,0,-108],[0.,0.,.1],(-.033,.313,-.028),90)
        if p=='fit_fast_park':
            return move('open',h.xyz,[0.,0.,.1],(-.165,.313,-.165),45,260)
        if p=='fit_fast_open':
            return move('rise',h.xyz+[0,0,98],[-.05,-.15,0])
        if p=='fit_fast_rise':
            return move('view',h.xyz+[-250,-20,153],[0,-1.25,0],head=(.51,.90))
        if p=='fit_fast_view':
            views=[(.49,1.02),(.47,.78),(.51,1.11),(.51,.94)]
            if self.scan<len(views):
                self.scan+=1
                return move('view',h.xyz,head=views[self.scan-1],dwell=300)
            if b.stage in ('seat2','seat3') and hasattr(self,'rack_key'):
                n=2 if b.stage=='seat2' else 1
                self.end=None
                pts=np.asarray(self.seen)
                if len(pts):
                    idx=np.rint((self.rack_key[0]-pts[:,0])/34.)
                    votes=pts[:,:2].copy()
                    votes[:,0]+=34*idx
                    keep=(idx>=0)&(idx<n)&(np.linalg.norm(votes-self.rack_key[:2],axis=1)<5.4)
                    if len(set(idx[keep]))==n:
                        self.end=self.rack_key.copy()
                        self.end[:2]+=.33*(votes[keep].mean(0)-self.rack_key[:2])
                if self.end is None and self.scan<7:
                    self.scan+=1
                    return move('view',h.xyz,head=(.51,.95-.04*(self.scan-4)),dwell=290)
            else:self.end=row_center(np.asarray(self.seen))
            if self.end is None:return stop('screw row obscured')
            if b.stage=='seat3':
                self.option=0
            else:self.option=b.select(o,dict(task='Select an upright screw for the next flange hole. Prefer isolated end for thumb-index pinch. Check System0 previous approach.',stage=b.stage,observations=self.seen,estimated_end=self.end),[dict(method='isolate outermost head'),dict(method='approach second head from outboard side')])
            print('rack',self.end,self.option,len(self.seen))
            self.target=self.end-[34*self.option,0,0]
            if b.stage=='seat1':
                self.rack_key=self.end-[34.,0.,0.]
            if b.stage=='seat2':
                self.rack_key=self.end-[34.*(1-self.option),0.,0.]
            self.angle=.45
            if b.lane=='tilt' and b.stage=='seat4' and not getattr(self,'second',False):self.target+=[.25,-.35,0.]
            self.R=np.array([-.022,-.018,.0])
            self.contact=self.target-rotation(self.R)@[-18.6,.24,-22.5]
            if getattr(self,'second',False):self.contact += [.82,-1.02,0.] if b.lane=="tilt" else [.71,-.73,0.]
            if b.stage in ('seat1','seat2','seat3'):self.contact+=[.56,-.12,0.]
            self.pre=[.042,.308,.087]
            self.close=[.131,.308,.179]
            if getattr(self,'second',False):
                return move('near',self.contact+[-109.,-40.,110.],self.R,self.pre,yaw=self.angle)
            return move('over',self.contact+[0,0,80],self.R,self.pre,yaw=self.angle)
        if b.stage=='seat1' and p in ('fit_fast_high','fit_fast_outer','fit_fast_side','fit_fast_above'):
            if status!='achieved' or min(h.load[0],h.load[2])<.08:return stop('corner grip or approach '+status)
            self.wrist=logrot(rotation([0,0,1.002])@rotation([.04,.12,0.]))
            self.tcp=self.base+[-8.5,50.,0.]-rotation(self.wrist)@[-21.8,.72,-22.4]
            self.release=False
            step,off,rate={'fit_fast_high':('above',[12.,12.,15.],98),'fit_fast_above':('install',[-.38,.22,4.5],24)}[p]
            a=move(step,self.tcp+off,self.wrist,self.close,rate,head=(0,.94),yaw=self.angle)
            a.goal.aux['product']=[.23,0.,-.245,0.]
            return a
        if p=='fit_fast_near':
            return move('over',self.contact+[0,0,80],self.R,self.pre,yaw=self.angle)
        if p=='fit_fast_over' and b.stage in ('seat2','seat3') and status=='achieved':
            yaw=-.62
            if b.stage=='seat3':
                opts=[dict(method='rotate housing away from coil to prevent side load. check opposing loads during short lift',yaw=-1.43),dict(method='moderate rotation and approach offset from rear, preserve wrist reserve',yaw=-1.19)]
                i=b.select(o,dict(task='Pick last visible M3 near a coil. Choose thumb clearance and approach based on pressure history and likely slip.',screw=self.target,hand=h.xyz,pressure=h.load),opts) if b.select else 0
                yaw=opts[i]['yaw']
            self.R=logrot(rotation([0,0,yaw])@rotation([-.022,-.018,0.]))
            self.contact=self.target-rotation(self.R)@([-19.,.42,-22.5] if b.stage=='seat2' else [-18.3,.94,-22.5])
            return move('shift',self.contact+[0,0,63],self.R,self.pre,90,yaw=self.angle)
        if p in ('fit_fast_over','fit_fast_shift') and status=='achieved':
            return move('lower',self.contact+[0,0,6],self.R,self.pre,76,yaw=self.angle)
        if p=='fit_fast_lower' and status=='achieved':
            return move('touch',self.contact,self.R,self.pre,20,yaw=self.angle)
        if p=='fit_fast_touch' and norm(self.contact-h.xyz)<5:
            return move('grip',h.xyz,self.R,self.close,18,155,yaw=self.angle)
        if p=='fit_fast_grip':
            return move('probe',h.xyz+[0,0,9],self.R,self.close,22,105,yaw=self.angle)
        if p=='fit_fast_probe' and (min(h.load[0],h.load[2])>.1 or min((np.array(self.close)-h.flex)[[0,2]])>.004):
            return move('lift',h.xyz+[0,0,83],self.R,self.close,62,100,yaw=self.angle)
        if p in ('fit_fast_lift','fit_fast_out','fit_fast_in','fit_fast_turn','fit_fast_high','fit_fast_swivel','fit_fast_above'):
            if min(h.load[0],h.load[2])<.095 and min((np.array(self.close)-h.flex)[[0,2]])<.003:
                return stop('lost screw during transport')
            def carry(n,x,r,speed=157):
                return move(n,x,r,self.close,speed,head=(0,.94),yaw=self.angle)
            if status=='replan':return stop('transport corridor unreachable')
            if p=='fit_fast_lift':
                if b.stage=='seat3':self.close=[.136,.308,.184]
                return carry('out',[248.,465.,980.],self.R)
            if p=='fit_fast_out':
                return carry('in',[245.,140.,990.] if getattr(self,'second',False) else [245.,137.,995.],self.R)
            if b.stage in ('seat2','seat3') and p in ('fit_fast_in','fit_fast_turn','fit_fast_high','fit_fast_swivel','fit_fast_above'):
                outer=b.stage=='seat2'
                if p=='fit_fast_in':
                    if min(h.load[0],h.load[2])<.24:self.close=[.14,.308,.188] if b.stage=='seat3' else [.147,.308,.195]
                    return carry('turn',self.base+[-23,21,196],[.035,.05,-.3])
                self.release=False
                self.seat=self.base+([47.5,50.,0.] if outer else [8.5,22.,0.])
                if not outer:
                    view=o.points.get('fixture_rim')
                    if view is not None and norm(view[:3]-self.base)<20:
                        self.flange=view[:3].copy()
                        self.palm_yaw=view[3]
                    print('fixture_rim',view)
                    self.seat=getattr(self,'flange',self.base)+rotation([0,0,getattr(self,'palm_yaw',0.)])@[8.5,22.,0.]
                self.wrist=logrot(rotation([0,0,1.34 if outer else .97])@rotation([.055,.115,0] if outer else [.074,.108,0]))
                self.tcp=self.seat-rotation(self.wrist)@([-25.35,1.9,-21.9] if outer else [-23.44,1.06,-22.17])
                if not outer:
                    step,off,rate={'fit_fast_turn':('high',[8.,12.,151.],113),'fit_fast_high':('above',[.4,1.,18.],94),'fit_fast_above':('install',[.45,1.48,3.19],25)}[p]
                    a=carry(step,self.tcp+off,self.wrist,rate)
                    self.release=False
                    a.goal.aux['product']=[-.24,0.,-.24,0.]
                    a.goal.grip[:]=[self.close[0],-.17,self.close[2]]
                    return a
                if p=='fit_fast_turn':return carry('high',self.tcp+[0,0,152],self.wrist)
                if p=='fit_fast_high':return carry('swivel',self.tcp+[-30.,8.,118.],self.wrist,84)
                if p=='fit_fast_swivel':return carry('above',self.tcp+[-11.,4.,28.],self.wrist,86)
                return carry('install',self.tcp+([1.58,-1.22,3.38] if outer else [-.25,-.2,4.8]),self.wrist,24)
            if b.stage in ('seat0','seat1') and p in ('fit_fast_in','fit_fast_turn','fit_fast_high','fit_fast_above'):
                right=b.stage=='seat1'
                if right and p=='fit_fast_in':return carry('turn',self.base+[-23,21,194],[.035,.05,-.3])
                if p=='fit_fast_above' and not right:
                    self.release=False
                    R=rotation([0,0,-2.14])@rotation([.036,.096,0])
                    self.wrist=logrot(R)
                    target=self.base+[-47.5,22.,0.]
                    if o.search.deck is not None and norm(o.search.deck-self.base)<5.:
                        target=o.search.deck+[-47.5,22.,0.]
                        self.base=o.search.deck.copy()
                    print('observed deck',o.search.deck,self.base)
                    self.tcp=target-R@[-21.57,.85,-22.3]
                    return carry('install',self.tcp+[.98,.58,4.4],self.wrist,23)
                self.seat=self.base+[-28,36,0]+np.array([19.5,14.,0.])*(1 if right else -1)
                self.wrist=logrot(rotation([0,0,1.002 if right else -2.14])@rotation([.087,.144,0]))
                if not right:self.wrist=logrot(rotation([0,0,-2.14])@rotation([.01,.045,0]))
                self.tcp=self.seat-rotation(self.wrist)@[-20.3,.7,-22.4]
                if p in ('fit_fast_in','fit_fast_turn'):
                    return carry('high',self.tcp+([15,12,156] if right else [-16,-13,156]),self.wrist)
                if p=='fit_fast_high' and status=='achieved':
                    return carry('above',self.tcp+([8,7,15] if right else [-8,-7,12]),self.wrist,109)
                if p=='fit_fast_above' and status=='achieved':
                    self.release=False
                    return carry('install',self.tcp+([-.55,.36,5.09] if right else [1.04,-.25,5.04]),self.wrist,31)
                return stop('finger approach '+status)
            if p=='fit_fast_in' and getattr(self,'second',False):
                return carry('turn',self.base+[-23,21,194],[.035,.05,-.3])
            if p in ('fit_fast_in','fit_fast_turn'):
                self.seat=self.base+([19.5,-22.,0.] if getattr(self,'second',False) else [-19.5,-50.,0.])
                self.wrist=logrot(rotation([0,0,1.002 if getattr(self,'second',False) else -2.14])@rotation([.028,.063,0]))
                self.tcp=self.seat-rotation(self.wrist)@[-21.5,1.,-22.]
                return carry('high',self.tcp+[0,0,158 if getattr(self,'second',False) else 156],self.wrist)
            if p=='fit_fast_high' and status=='achieved':
                return carry('above',self.tcp+([8,7,12] if getattr(self,'second',False) else [-8,-7,12]),self.wrist,113)
            if p=='fit_fast_above' and status=='achieved':
                self.release=b.select(o,dict(task='Guided M3 gravity drop into thumb flange. Choose release sequence under grip load, keep head upright.',lane=b.lane,observed_palm=self.base,wrist=h.xyz,load=h.load,flex=h.flex),[dict(method='simultaneous nail opening'),dict(method='gradual unload and open')]) if b.select else 0
                bias=[.72,.03,5.45] if b.lane=='tilt' else [.47,-.07,5.48]
                return carry('install',self.tcp+([-.405,.38,5.7] if getattr(self,'second',False) else bias),self.wrist,31)
        if p=='fit_fast_install' and status=='achieved' and max(h.load)<4:
            if self.release:
                return move('unload',h.xyz,self.wrist,[.132,-.17,.178] if b.stage=="seat3" else [.116,.308,.167],15,62,head=(0,.94),yaw=self.angle)
        if p in ('fit_fast_unload','fit_fast_install'):
            return move('open_tip',h.xyz,self.wrist,[.084,-.17,.145] if b.stage=="seat3" else [.084,-.17 if b.stage=='seat3' else .308,.145],25,200,head=(0,.94),yaw=self.angle)
        if p=='fit_fast_open_tip' and b.stage=='seat3' and max(h.load[0],h.load[2])<.18:
            return move('guide_thumb',h.xyz+[.5,-.5,.25],self.wrist,[.074,-.17,.191],11,230,head=(0,.94),yaw=self.angle)
        if p=='fit_fast_guide_thumb':
            return move('back_thumb',h.xyz,self.wrist,[.068,-.17,.135],11,155,head=(0,.94),yaw=self.angle)
        if p in ('fit_fast_back_thumb','fit_fast_open_tip'):
            return move('check',h.xyz+([14,12,60] if b.stage in ('seat1','seat2','seat3') else [-14,-12,60]),self.wrist,[.06,-.17 if b.stage=='seat3' else .308,.13],65,160,head=(0,.94),yaw=self.angle)
        return stop('inspect screw alignment '+p)
