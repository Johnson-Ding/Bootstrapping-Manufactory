"""Screw rack search using only head RGB-D samples on the work surface."""
import numpy as np
from goal_harness import logrot,rotation,norm
from runtime import Request

def visible(xyz,masks,out):
    from driver import cap
    cap(xyz,masks,out)
    x,y,z=xyz.transpose(2,0,1)
    near=(y>595)&(y<780)&(x>245)&(x<710)
    fallen=xyz[near&(z>781.4)&(z<787.2)&(x<430)&(y>650)&(y<710)]
    if len(fallen):out["tray_low"]=fallen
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

def row_center(q):
    # Six fasteners on 34 mm centers. Require several concurrent heads and
    # reject competing hypotheses before extrapolating across a hidden one.
    if len(q)<3:return
    best=None
    for pt in q:
        delta=(q[:,0]-pt[0])/34
        group=np.rint(delta)
        mask=(abs(delta-group)<.13)&(abs(q[:,1]-pt[1])<4)&(abs(group)<6)
        n=len(set(group[mask]))
        if n<3 or np.ptp(group[mask])>5:continue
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
        if p=='fit_tool_f2_stow_rest' or p.startswith('fit_load_'):
            from product_test import run
            return run(self,b,o,status)
        if p.startswith('fit_tool_f2_') or p=='fit_fast_check' and b.stage=='seat3':
            from pair_f2 import run
            return run(self,b,o,status)
        if b.stage in ('seat2','seat3') and (p.startswith('fit_fast_module_') or p in ('fit_fast_in','fit_fast_turn','fit_fast_high','fit_fast_above','fit_fast_install','fit_fast_open_tip','fit_fast_check')):
            from mount2 import screw
            return screw(self,b,o,status)
        if p=='fit_tool_f1_hold_rest' or p.startswith('fit_stack_'):
            from stack import stack
            return stack(self,b,o,status)
        if p=='fit_recover_observe':
            if self.base is None:return Request('blocked','look at palm after F1 release',(p,status))
            b.stage='seat0'
            self.second=False
            self.base=o.points.get('palm_face',self.base)
            self.seen=[]
            self.scan=0
        elif p=='fit_tool_pair_next_free' or p.startswith('fit_recover'):
            from recover import recover
            return recover(self,b,o,status)
        if p=='fit_fast_unwind_clear' or p.startswith('fit_tool_pair_next'):
            from next_driver import drive
            return drive(self,b,o,status)
        if p=='fit_fast_turn' and getattr(self,'second',False) or p.startswith('fit_fast_unwind'):
            from overhand import approach
            return approach(self,b,o,status)
        if p=='fit_tool_pair_park' and status=='achieved':
            self.second=True
            self.seen=[]
            self.scan=0
            del self.driver
            b.stage='seat5'
        if p=='fit_fast_check' and b.stage=='seat0':
            b.stage='seat1'
            self.second=False
            self.scan=0
            self.seen=[]
            return b.move(o,'fit_fast_escape',[255.,139.,1010.],side='left',rot=[0,-.23,-.27],grip=-.16,speed=145,dwell=110,aux={'head':[.5,.91]},watch='')
        if p=='fit_fast_check' and b.stage=='seat1' or p.startswith('fit_tool_f1_'):
            from pair_f1 import run
            return run(self,b,o,status)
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
        if p=='fit_recover_observe' or p.startswith('fit_fast_swing'):
            if status!='achieved':return stop('swing '+status)
            count=4 if p=='fit_recover_observe' else int(p[-1])-1
            if count==0:return move('gate',[260.,385.,1020.],[0,-.75,0])
            goal=rotation([0,-.75,0])
            step=rotation(logrot(goal@h.R.T)/count)@h.R
            return move('swing'+str(count),h.xyz+([244.,145.,991.]-h.xyz)/count,logrot(step),head=(.51,.95))
        if p=='fit_tool_pair_park':
            return move('escape',h.xyz+[-121,101,144],[0,-.3,0])
        if p=='fit_fast_escape':
            return move('gate',[260.,385.,1020.],[0,-.75,0])
        if p=='fit_fast_gate' and b.stage=='seat3':return move('view',h.xyz,dwell=155)
        if p=='fit_fast_gate' and b.stage in ('seat1','seat2'):
            return move('view',[244.,550.,1100.],[0,-1.20,0],head=(.51,.90))
        if p=='fit_fast_gate':
            return move('view',[295.,564.,1067.],[0,-1.25,0],head=(.51,.90))
        if p=='fit_mount_inspect':
            if 'thumb_on_palm' not in o.points:return stop('inspect flange with head unoccluded')
            b.stage='seat4'
            if getattr(b,'program_mode',False):
                return move('view',[295.,564.,1067.],[0,-1.25,0],head=(.51,.90))
            self.anchor=h.xyz.copy()
            return move('park',h.xyz+[0,0,-108],[0.,0.,.1],(-.033,.313,-.028),90)
        if p=='fit_fast_park':
            return move('open',h.xyz,[0.,0.,.1],(-.165,.313,-.165),45,260)
        if p=='fit_fast_open':
            return move('rise',h.xyz+[0,0,98],[-.05,-.15,0])
        if p=='fit_fast_rise':
            return move('view',h.xyz+[-250,-20,153],[0,-1.25,0],head=(.51,.90))
        if p in ('fit_fast_view','fit_fast_recenter') and hasattr(self,'center'):
            if status!='achieved':return stop('recovery motion rejected')
            if getattr(self,'ready',False):
                del self.center
                self.scan=0
                self.seen=[]
                return move('ready',h.xyz,logrot(h.R),dwell=240)
            x,r,self.ready=self.center()
            return move('recenter',x,r,speed=148,dwell=65)
        if p=='fit_fast_ready':
            return move('view',h.xyz,logrot(h.R),dwell=205)
        if p=='fit_fast_view':
            views=[(.49,1.02),(.47,.78),(.51,1.11),(.51,.94)]
            if self.scan<len(views):
                self.scan+=1
                return move('view',h.xyz,head=views[self.scan-1],dwell=300)
            if b.stage in ('seat2','seat3'):
                q=np.asarray(self.seen)
                if not len(q):return stop('no rack returns')
                center=self.rack-[34 if b.stage=='seat2' else 68,0.,0.]
                v=q[np.linalg.norm(q[:,:2]-center[:2],axis=1)<4.7]
                if not len(v):return stop('remaining screw not observed')
                self.end=center.copy()
                self.end[:2]=.65*center[:2]+.35*np.median(v[:,:2],0)
                choices=[dict(method='yaw before descending to avoid the neighbouring coil, then verify grip',speed=76),dict(method='straight descent at reduced speed if clearance is visible',speed=52)]
                self.option=b.select(o,dict(task='Choose how to pick the last observed screw. Read this skill as optional advice and choose by observed clearances and tracking.',skill=open('../.agents/skills/n1-assembly/SKILL.md').read(),observations=v,estimated_end=self.end),choices)
                self.target=self.end+[.32,-.86,0.]
            else:
                self.end=row_center(np.asarray(self.seen))
                if self.end is None:return stop('screw row obscured')
                self.option=b.select(o,dict(task='Select a reachable end for an upright screw. Keep the thumb placed and avoid the pad below the line of heads.',observations=self.seen,estimated_end=self.end),[dict(method='isolate outermost head'),dict(method='approach second head from outboard side')])
                self.target=self.end-[34*self.option,0,0]
                if b.stage=='seat1':
                    self.rack=self.end.copy()
            self.retried=False
            self.angle=.45
            self.R=np.array([-.022,-.018,.0])
            if b.stage=="seat3" and self.option==0:self.R=logrot(rotation([0,0,-.88])@rotation(self.R))
            self.contact=self.target-rotation(self.R)@[-19.45,.24,-22.5]
            if getattr(self,'second',False) and b.stage!='seat3':self.contact += [.82,-1.02,0.]
            self.pre=[.074,.308,.087]
            self.close=[.131,.308,.179]
            return move('over',self.contact+[0,0,80],self.R,self.pre,yaw=self.angle)
        if getattr(b,'program_mode',False) and p=='fit_fast_lower' and status=='timeout' and b.stage in ('seat1','seat2','seat3'):
            if self.retried:return stop('repeated obstruction at screw rack')
            self.retried=True
            self.last_target=b.last_move.goal.xyz
            del self.contact
        if b.stage in ('seat2','seat3') and p=='fit_fast_lower' and status=='timeout' and not hasattr(self,'contact'):
            self.angle=.45
            self.pre=[.074,.308,.087]
            self.close=[.131,.308,.179]
            self.option=0
            self.R=logrot(rotation([0.,0.,-.798])@rotation([-.022,-.018,.0]))
            self.target=np.asarray(self.last_target)+rotation([-.022,-.018,0.])@[-18.6,.24,-22.5]-[.36,-.32,6.]
            self.contact=self.target-rotation(self.R)@[-19.45,.24,-22.5]
            return move('unload',h.xyz+[0,0,84],logrot(h.R),self.pre,92,yaw=self.angle)
        if b.stage=='seat1' and p=='fit_fast_lower' and status=='timeout' and not hasattr(self,'contact'):
            self.R=np.array([-.022,-.018,0.])
            self.angle=.45
            self.pre=[.074,.308,.087]
            self.close=[.131,.308,.179]
            self.contact=np.asarray(self.last_target)+[34.32,-.98,-6.10]
            return move('unload',h.xyz+[0,0,66],self.R,self.pre,92,yaw=self.angle)
        if p=='fit_fast_unload' and status=='achieved':
            return move('over',self.contact+[0,0,80],self.R,self.pre,yaw=self.angle)
        if p=='fit_fast_over' and status=='achieved':
            return move('lower',self.contact+[0,0,6],self.R,self.pre,52 if b.stage in ("seat2","seat3") and self.option else 76,yaw=self.angle)
        if p=='fit_fast_lower' and status=='achieved':
            return move('touch',self.contact,self.R,self.pre,20,yaw=self.angle)
        if p=='fit_fast_touch' and norm(self.contact-h.xyz)<5:
            return move('grip',h.xyz,self.R,self.close,18,155,yaw=self.angle)
        if p=='fit_fast_grip':
            return move('probe',h.xyz+[0,0,9],self.R,self.close,22,105,yaw=self.angle)
        if p=='fit_fast_probe' and (min(h.load[0],h.load[2])>.1 or min((np.array(self.close)-h.flex)[[0,2]])>.004):
            return move('lift',h.xyz+[0,0,83],self.R,self.close,62,100,yaw=self.angle)
        if b.stage in ('seat2','seat3') and p=='fit_fast_out' and min(h.load[0],h.load[2])>.045:
            self.close=[.141,.308,.189]
            return move('in',[245.,137.,995.],self.R,self.close,152,head=(0,.94),yaw=self.angle)
        if p in ('fit_fast_lift','fit_fast_out','fit_fast_in','fit_fast_turn','fit_fast_high','fit_fast_above'):
            if min(h.load[0],h.load[2])<.095 and min((np.array(self.close)-h.flex)[[0,2]])<.003:
                return stop('lost screw during transport')
            def carry(n,x,r,speed=157):
                return move(n,x,r,self.close,speed,head=(0,.94),yaw=self.angle)
            if p=='fit_fast_out' and status=='replan' and b.stage=='seat1' and not hasattr(self,'lift_again'):
                self.lift_again=True
                return carry('out',[292,475,1030],self.R,115)
            if status=='replan':return stop('transport corridor unreachable')
            if p=='fit_fast_lift':
                return carry('out',[248.,465.,980.],self.R)
            if p=='fit_fast_out':
                return carry('in',[245.,140.,990.] if getattr(self,'second',False) else [245.,137.,995.],self.R)
            if p=='fit_fast_in' and b.stage in ('seat2','seat3'):return stop('wrist transfer')
            if p=='fit_fast_in' and (getattr(self,'second',False) or b.stage=='seat1'):
                return carry('turn',self.base+[-23,21,194],[.035,.05,-.3])
            if p in ('fit_fast_in','fit_fast_turn'):
                self.seat=self.base+([-8.5,50.,0.] if b.stage=='seat1' else [-47.5,22.,0.] if b.stage=='seat0' else [19.5,-22.,0.] if getattr(self,'second',False) else [-19.5,-50.,0.])
                self.wrist=logrot(rotation([0,0,1.002 if b.stage=='seat1' or getattr(self,'second',False) else -2.14])@rotation([.087,.144,0] if b.stage in ('seat0','seat1') else [.028,.063,0]))
                self.tcp=self.seat-rotation(self.wrist)@[-21.5,1.,-22.]
                return carry('high',self.tcp+([15,12,156] if b.stage=='seat1' else [-16.,-13.,156.] if b.stage=='seat0' else [0,0,158 if getattr(self,'second',False) else 156]),self.wrist)
            if p=='fit_fast_high' and status=='achieved' and b.stage=='seat1':
                self.wrist=logrot(rotation([0,0,1.002])@rotation([.087,.144,0]))
                self.tcp=self.base+[-8.5,50.,0.]-rotation(self.wrist)@[-21.5,1.,-22.]
                return carry('above',self.tcp+[8,7,15],self.wrist,108)
            if p=='fit_fast_high' and status=='achieved':
                return carry('above',self.tcp+([8,7,12] if b.stage=='seat1' or getattr(self,'second',False) else [-8,-7,12]),self.wrist,113)
            if p=='fit_fast_above' and status=='achieved':
                return carry('install',self.tcp+([-.55,.36,5.09] if b.stage=='seat1' else [-.405,.38,5.7] if getattr(self,'second',False) else ([1.04,-.25,5.04] if b.stage=='seat0' else [.405,-.38,5.7])),self.wrist,31)
        if p=='fit_fast_install' and (status=='achieved' or (b.stage=='seat1' and status=='timeout' and min(h.load[0],h.load[2])>.15)) and max(h.load)<4:
            return move('open_tip',h.xyz,self.wrist,[.084,.308,.145],25,200,head=(0,.94),yaw=self.angle)
        if p=='fit_fast_open_tip':
            return move('check',h.xyz+([14,12,60] if b.stage=='seat1' else [-14,-12,60]),self.wrist,[.06,.308,.13],65,160,head=(0,.94),yaw=self.angle)
        return stop('inspect screw alignment '+p)
