"""Plan driver pickup from observed cap and spindle support clearance."""
import numpy as np
from goal_harness import rotation,logrot,norm
from runtime import Request

def cap(xyz,masks,out):
    x,y,z=xyz.transpose(2,0,1)
    orange=masks['orange']|masks['shoe']
    top=xyz[orange&(x>210)&(x<685)&(y<-380)&(y>-740)&(z>935)&(z<985)]
    if len(top)>=4:
        q=top[abs(top[:,2]-np.median(top[:,2]))<.6]
        if len(q)>3 and max(np.ptp(q,0))<44:
            out['tool_cap']=.5*(q.max(0)+q.min(0))
            out['tool_span']=np.ptp(q,0)

class Driver:
    def __init__(self,base):
        self.base=base
        self.caps=[]
    def step(self,b,o,status):
        p=b.phase
        h=o.hands['right']
        left=o.hands['left']
        if 'tool_cap' in o.points:self.caps.append(o.points['tool_cap'])
        def move(n,x,rot=(0,0,0),grip=-.165,speed=150,dwell=85,head=(-.51,.96),side='right'):
            a=b.move(o,'fit_tool_'+n,x,side=side,rot=rot,grip=grip,speed=speed,dwell=dwell,aux={'head':list(head)},watch='')
            return a
        def stop(why):
            b.reason=why
            return Request('blocked',why,(p,status))
        if p in ('fit_fast_check','fit_tool_rescan'):
            obs=[v for k,v in o.points.items() if k.startswith('screw') and norm(v-(self.base+[-19.5,-50.,10.5]))<5.]
            nominal=self.base+[-19.5,-50.,10.5]
            obs.extend(pt for pt in o.points.get('crown',[]) if norm(pt-nominal)<4.)
            print('screw confirmation',obs)
            if not obs and p=='fit_fast_check':
                return move('rescan',left.xyz+[27,117,115],logrot(left.R),side='left',head=(-.16,1.1),dwell=260)
            self.head=np.mean(obs,axis=0) if obs else nominal
            self.back=b.select(o,dict(task='Check thumb fastener with driver, select reverse run to find thread start before bracing. Head may be partly occluded, stop on loss of opposition.',lane=b.lane,visual_hits=obs,flange=self.base,probe=self.head),[dict(method='light reverse'),dict(method='longer reverse')]) if b.select else 0
            b.stage='tight4'
            return move('clear',left.xyz+([-158,85,47] if p=='fit_tool_rescan' else [-134,193,156]),logrot(rotation([0,-.45,0])@rotation([0,0,-1.9])),side='left')
        if p=='fit_tool_clear' and left.xyz[1]<50:
            return move('separate',left.xyz+[22,150,74],logrot(left.R),side='left',head=(-.23,.86))
        if p in ('fit_tool_clear','fit_tool_separate'):
            return move('view',h.xyz+[32,-81,43],[0,-.55,0],head=(-.51,.83),dwell=415)
        if p=='fit_tool_view':
            return move('inspect',h.xyz,logrot(h.R),head=(-.5,1.02),dwell=320)
        if p=='fit_tool_inspect' and self.caps:
            self.driver=np.median(self.caps,0)-[0,0,50.]
            self.grasp=self.driver+[0.,0.,11.]
            return move('over',self.grasp+[0,0,126],grip=-.185)
        if p=='fit_tool_over' and status=='achieved':
            return move('lower',self.grasp,grip=-.185,speed=86)
        if p=='fit_tool_lower' and norm(self.grasp-h.xyz)<4:
            return move('grip',h.xyz,grip=.21,dwell=270)
        if p=='fit_tool_grip' and h.load[2]>.1 and min(h.flex[:2])<.19:
            return move('probe',h.xyz+[0,0,22],grip=.21,speed=42,dwell=115)
        if p in ('fit_tool_probe','fit_tool_lift','fit_tool_cross','fit_tool_high'):
            if h.load[2]<.10 or min(h.flex[:2])>.20:return stop('driver no longer opposed')
            if p=='fit_tool_probe':return move('lift',h.xyz+[0,0,142],grip=.21,speed=159)
            if p=='fit_tool_lift':return move('cross',self.head+[42,-137,238],grip=.21,speed=158,head=(0,.90))
            if p=='fit_tool_cross':
                self.rot=np.array([.193,-.045 if b.lane=="clear" else -.034,0])
                self.center=.5*(self.head+self.base+[-19.5,-50.,10.5])+[-.6,-2.9,146.3]
                return move('high',self.center+[0,0,26],rot=self.rot,grip=.21,head=(0,.92))
            if p=='fit_tool_high' and status=='achieved':
                return move('engage',self.center,rot=self.rot,grip=.21,speed=34,head=(0,.92))
        if p=='fit_tool_engage' and h.load[2]>.35:
            a=move('backoff',self.center-[0,0,1.2],rot=self.rot,grip=.21,speed=6,dwell=730 if self.back else 550,head=(0,.92))
            a.goal.aux['power']=[-4.]
            return a
        if p=='fit_tool_backoff':
            return move('stop',h.xyz,rot=self.rot,grip=.21,dwell=85,head=(0,.92))
        if p=='fit_tool_stop':
            self.brace=self.base+[-71.,85.,27.]
            return move('pair_brace',self.brace,side='left',grip=-.15,dwell=135,head=(0,.90))
        if p=='fit_tool_pair_brace' and norm(left.xyz-self.brace)<6:
            self.slow=b.select(o,dict(task='Driver alignment after reverse. Maintain support, choose bit seating speed for shallow fastener slot.',head=self.head,driver=h.xyz,brace=left.xyz,support=left.load,housing=h.load,lane=b.lane),[dict(rpm='low'),dict(rpm='nominal')]) if b.select else 0
            self.target=.5*(self.head+self.base+[-19.5,-50.,10.5])+[-2.53 if b.lane=="tilt" else -2.65,-1.85,145.8]
            self.axis=logrot(h.R)
            return move('pair_fit',self.target,rot=self.axis,grip=.21,speed=8,head=(0,.90))
        if p=='fit_tool_pair_fit' and h.load[2]>.3:
            a=move('pair_seek',self.target+[-.38,.81,1.28],rot=self.axis,grip=.21,speed=5,dwell=115,head=(0,.90))
            a.goal.aux['power']=[.92]
            return a
        if p=='fit_tool_pair_seek' and h.load[2]>.3:
            a=move('pair_drive',self.target-[.13,-1.04,2.62],rot=self.axis,grip=.21,speed=5,dwell=6750,head=(0,.90))
            a.goal.aux['power']=[10. if self.slow else 7.]
            return a
        if p=='fit_tool_pair_drive':
            return move('pair_off',h.xyz,rot=logrot(h.R),grip=.21,dwell=150,head=(0,.90))
        if p=='fit_tool_pair_off' and h.load[2]>.1:
            return move('pair_withdraw',h.xyz+[0,0,74],rot=logrot(h.R),grip=.21,speed=60,head=(0,.90))
        if p=='fit_tool_pair_withdraw' and status=='achieved':
            return move('pair_park',self.base+[-32,-248,210],rot=logrot(h.R),grip=.21,speed=135,head=(0,.90))
        return stop('inspect driver '+p)
