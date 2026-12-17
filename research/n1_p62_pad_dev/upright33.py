"""Recover a fallen finger by the housing using the orange flange edge."""
import numpy as np
from goal_harness import norm,logrot,rotation
from runtime import Request

def scan(o):
    shoe=o.search.tray['shoe']
    if not len(shoe):return
    rim=shoe[(shoe[:,1]>275)&(shoe[:,1]<600)&(shoe[:,2]>823)&(shoe[:,2]<831)]
    if len(rim)<4:return
    group=max((rim[norms<41.] for norms in np.linalg.norm(rim[:,None]-rim,axis=2)),key=len)
    if len(group)<4:return
    v=np.linalg.svd(group[:,:2]-group[:,:2].mean(0),full_matrices=False)[2][0]
    if v[1]<0:v=-v
    if np.ptp(group[:,:2]@v)<17:return
    az=np.arctan2(-v[0],v[1])
    A=rotation([0.,0.,az])@rotation([0.,-.117,0.])
    return (group.max(0)+group.min(0))*.5+A@[2.5,0.,-24.],A,len(group)

def step(f,b,o,status):
    h=o.hands['left']
    p=b.phase
    def move(step,x,R,speed=139,dwell=100,head=(.50,.96),hold=False):
        a=b.move(o,'fit_rescue_'+step,x,grip=.12 if hold else -.105,side='left',rot=logrot(R),speed=speed,dwell=dwell,aux={'head':list(head),'opposition':[0.,0.]},watch='')
        if step not in ('gate','look','scan','check','around'):a.goal.aux['product']=[-.24,0.,0.,0.]
        if step in ("unload","scan2","clear"):a.goal.grip[:]=[-.21,-.21,-.21]
        if hold:a.goal.grip[:]=[.052,.038,.068]
        return a
    def stop(why):
        b.reason=why
        return Request('blocked',why,(p,status))
    if p=='fit_rescue_hover' and status=='replan' and min(h.load[1:])>.1:
        # Reorient in free space before setting the foot on the bench.
        v=b.select(o,dict(task='Prior choice reach through open front rejected before any motion by IK preview. Recheck System0 refusal. Set upright away from the palm and gate. Choose bench clearance, avoiding the motor.',loads=h.load,wrist=h.xyz,palm=f.base,lane=b.lane),[dict(height=82),dict(height=96)]) if b.select else 0
        x=h.xyz+[-45.,0.,96 if v else 82]
        f.axis=rotation([-.39,1.59,.058])
        return move('bypass',x,h.R,93,110,head=(0,1.),hold=True)
    if p=='fit_rescue_stand' and h.xyz[2]<893. and status=='timeout':
        return move('unload',h.xyz,h.R,41,245,head=(0.,1.1))
    if status!='achieved':return stop('upright '+status)
    if p=='fit_tool_pair_next_free':
        b.stage='f1'
        f.rims=[]
        return move('gate',np.array([255.,375.,1007.]),rotation([0.,-.70,0.]))
    if p=='fit_rescue_gate':
        return move('look',[244.,550.,1100.],rotation([0.,-1.2,0.]),dwell=350)
    if p in ('fit_rescue_look','fit_rescue_scan','fit_rescue_check'):
        sample=scan(o)
        if sample is not None:f.rims.append(sample)
        if p=='fit_rescue_look':return move('scan',h.xyz,h.R,head=(.49,1.1),dwell=270)
        if p=='fit_rescue_scan':return move('check',h.xyz,h.R,head=(.51,.84),dwell=295)
        if not f.rims:return stop('vertical shoe not visible')
        f.foot,f.axis,n=max(f.rims,key=lambda v:v[2])
        print('rim',[(pt.round(2),logrot(rot).round(3),n)for pt,rot,n in f.rims])
        depth=b.select(o,dict(task='Retrieve a fallen finger by its exposed drive case. Select depth below the flange edge to grip without hitting the bench. Stay clear of the gate.',rim_center=f.foot,surface=logrot(f.axis),n=n,hand=h.xyz,lane=b.lane),[dict(offset_mm=50),dict(offset_mm=48)]) if b.select else 0
        f.length=48. if depth else 50.
        f.grasp=f.foot+f.axis@[-99. if b.lane=='tilt' else -91.,-5.,11.]
        return move('around',f.grasp+[-110,61,129],f.axis)
    if p=='fit_rescue_around':
        bend=rotation([0,0,-.24])
        f.grasp=f.foot+f.axis@([-43,-5.,0.]+bend@[-59. if b.lane=='tilt' else -57.,0.,15.5])
        f.axis=f.axis@bend@rotation([-.13,-.12,0.])
        return move('above',f.grasp+[-25,5,83],f.axis)
    if p=='fit_rescue_above':return move('down',f.grasp,f.axis,63)
    if p=='fit_rescue_down':return move('pinch',h.xyz,h.R,25,235,hold=True)
    if p=='fit_rescue_pinch':return move('test',h.xyz+[-13,7,12],h.R,34,140,hold=True)
    if p=='fit_rescue_open':return move('away',h.xyz+[0,0,110],h.R,82,210,head=(0.,.93))
    if p=='fit_rescue_away':return stop('inspect base clearance')
    if p=='fit_rescue_unload':return move('scan2',h.xyz+[5.,-4.,74.],h.R,69,240,head=(0.,1.1))
    if p in ('fit_rescue_scan2','fit_rescue_clear','fit_rescue_view','fit_rescue_view2'):
        if p=='fit_rescue_scan2': f.views=[]
        v=o.points.get('stand_rim')
        if v is not None:f.views.extend(v)
        if p=='fit_rescue_scan2':return move('clear',h.xyz+[-60,14,59],rotation([0.,.72,0.]),117,220,head=(.30,1.08))
        if p=='fit_rescue_clear':return move('view',h.xyz+[-64,65,28],rotation([0.,-.86,0.]),116,250,head=(.24,1.21))
        if p=='fit_rescue_view':return move('view2',h.xyz,h.R,90,285,head=(.43,1.1))
        rim=np.array(f.views)
        print('upright rim',len(rim),rim[:8].round(2))
        if len(rim)<6:return stop('shoe occluded')
        center=np.median(rim,0)
        rim=rim[np.linalg.norm(rim-center,axis=1)<48]
        if len(rim)<6 or np.ptp(rim[:,1])<12:return stop('shoe edge incomplete')
        f.component=np.array([rim[:,0].min()+23.9,(rim[:,1].max()+rim[:,1].min())*.5,np.median(rim[:,2])-5.])
        print('component',f.component,'span',np.ptp(rim,0))
        f.low=b.select(o,dict(task='Regrasp upright finger at its lower drive with left thumb and index. Choose approach pitch to clear tip.',base=f.component,hand=h.xyz,rim_span=np.ptp(rim,0)),[dict(pitch=-1.04),dict(pitch=-.99)]) if b.select else 0
        f.R=rotation([0,0,-.292])@rotation([0,-.99 if f.low else -1.04,0])@rotation([0,0,.37])
        f.pick=f.component+[-6.4,8.9,31.8]
        p='ready'
    if p=='ready' or p.startswith('fit_rescue_case'):
        def case(step,x,R,grip=False,speed=110,dwell=120):
            a=move('case'+step,x,R,speed,dwell,head=(.17,1.05))
            a.goal.aux['opposition']=[.74,0.]
            a.goal.aux['product']=[-.168 if step in ('hover','place','loose','free','out') else 0.,0.,0.,0.]
            a.goal.grip[:]=[-.005,-.25,-.005] if grip else [-.208,-.25,-.208]
            return a
        if p=='ready':return case('near',f.pick+[-97,13,102],f.R)
        if p=='fit_rescue_casenear':
            f.pick[0]-=2.
            return case('above',f.pick+[-77,2,8],f.R,speed=75)
        if p=='fit_rescue_caseabove':return case('low',f.pick,f.R,speed=69)
        if p=='fit_rescue_caselow':return case('close',h.xyz,f.R,True,36,255)
        if p=='fit_rescue_caseclose':return case('test',h.xyz+[0,0,22],f.R,True,46)
        if p=='fit_rescue_caseplace':
            return case('loose',h.xyz,h.R,False,26,240)
        if p=='fit_rescue_caseloose':
            return case('free',h.xyz+[-65.,7.,7.],h.R,False,58)
        if p=='fit_rescue_casefree':
            return case('out',h.xyz+[-77.,17.,102.],h.R,False,92)
        if p=='fit_rescue_caseout':
            return stop('inspect seat')
        if min(h.load[0],h.load[2])<.1:return stop('insufficient opposition at drive')
        if p=='fit_rescue_casetest':return case('lift',h.xyz+[0,0,131],f.R,True,104)
        if p=='fit_rescue_caselift':
            return case('pass',f.base+[-135,101,113],f.R,True,96)
        if p=='fit_rescue_casepass':
            # Allow for yaw creep under the measured opposed load.
            f.rest=rotation([-.262,-1.113,.287])
            f.offset=f.R.T@(f.component-f.pick+[.47,3.,1.5])
            deck=o.search.deck
            if deck is not None and norm(deck-f.base)<5.:f.base=deck
            print('palm',deck,f.base)
            f.dest=f.base+[-24.96,36.39,0]-f.rest@f.offset
            return case('hover',f.dest+[0,0,68],f.rest,True,86)
        if p=='fit_rescue_casehover':return case('place',f.dest+[0,0,9.5],f.rest,True,46)
        return stop('check vertical finger')
    if h.load[2]<.10 or max(h.load[:2])<.10:return stop('opposition lost')
    def carry(s,x,r,speed=142):
        return move(s,x,r,speed,110,head=(0.,.93),hold=True)
    if p=='fit_rescue_test':return carry('up',h.xyz+[-65,48,67],h.R,110)
    if p=='fit_rescue_up':
        return carry('outside',h.xyz+[0,105,35],h.R)
    if p=='fit_rescue_outside':
        return carry('edge',[240,428,982],h.R)
    if p=='fit_rescue_edge':return carry('inside',[240,137,997],h.R)
    if p=='fit_rescue_inside':
        f.turn=b.select(o,dict(task='Right the fallen finger after crossing the open gate. Gripped at tip with thumb and second finger. Choose overhead height to avoid adjacent upright finger during rotation.',load=h.load,tcp=h.xyz,seat=f.base,lane=b.lane),[dict(clearance=86),dict(clearance=108)]) if b.select else 0
        f.axis=rotation([-.214,.16,-.052])@rotation([0,0,.12])@rotation([0,1.08,0])
        f.pinched=np.array([99.,9.,-49.])
        return carry('cross',[293,51 if b.lane=='tilt' else 9,1072 if f.turn else 1050],f.axis,81)
    if p in ('fit_rescue_cross','fit_rescue_reach','fit_rescue_hover'):
        if o.search.deck is not None and norm(o.search.deck-f.base)<6:f.base=o.search.deck
        f.axis=rotation([-.32,1.417 if b.lane=='tilt' else 1.49,.025])
        f.pinched=np.array([99.,9.,-49.])
        dest=f.base+[-28,36,0]-f.axis@f.pinched
        if p=='fit_rescue_cross':
            return carry('reach',dest+[-202,4,1],f.axis)
        if p=='fit_rescue_reach':
            keep=f.decision if hasattr(f,'decision') else b.select(o,dict(task='Choose low lateral approach under frame or set the finger upright for a second grasp. Check grip load trend and servo error.',h=h.xyz,deck=f.base,loads=h.load),[dict(method='reach through open front'),dict(method='stand on bench and regrasp')]) if b.select else 0
            if keep:return carry('stand',dest+[-164,-24,-87],f.axis,68)
            return carry('hover',dest+[0,2,13],f.axis)
        
        return carry('place',dest+[0,0,1],f.axis,48)
    if p=='fit_rescue_bypass':
        return carry('sideways',h.xyz+[0,135,0],h.R,123)
    if p=='fit_rescue_sideways':
        return carry('shift',f.base+[-193,193,94],f.axis,95)
    if p=='fit_rescue_shift':
        return carry('stand',[*h.xyz[:2],888.],f.axis,42)
    if p=='fit_rescue_stand':return move('unload',h.xyz,h.R,41,205,head=(0.,1.))
    if p=='fit_rescue_place':return move('open',h.xyz,h.R,32,215,head=(0.,.93))
    return stop('verify flange')
