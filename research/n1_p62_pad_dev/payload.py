"""Observe and present the test block. Physical feedback only."""
from goal_harness import logrot,rotation,norm
import numpy as np
from runtime import Request

def present(f,b,o,status):
    h=o.hands['right']
    p=b.phase.removeprefix('fit_fast_payload_')
    def stop(why):
        b.reason=why
        return Request('blocked',why,(p,status))
    if 'fixture_rim' in o.points:
        v=o.points['fixture_rim']
        if norm(v[:3]-f.flange)<14:
            f.flange=v[:3]
            f.palm_yaw=v[3]
    if 'weight' in o.points and p in ('fit_fast_isolate_finish_view','clear','scan','over'):
        x=o.points['weight']
        print('weight estimate',x)
        if abs(x[2]-800)<8:
            f.weight=getattr(f,'weight',[])+[x]
    def move(name,x,grip=-.19,r=(0.,0.,0.),s=120,d=110,prod=(-.21,-.14,-.21,0.),side='right',head=(-.20,1.01)):
        a=b.move(o,'fit_fast_payload_'+name,x,side=side,rot=r,grip=grip,speed=s,dwell=d,
                      aux={'head':list(head),'power':[0.],'opposition':[0.,0.],'product':list(prod)},watch='')
        if side=='right' and name not in ('scan','over'):
            a.goal.aux['opposition']=[0.,-.65]
            if grip>0:a.goal.grip[:]=[-.19,.021,.095]
        return a
    if p in ('release','reobserve'):
        from brain import GRAPH,near
        b.stage='release'
        weight=o.points.get('weight')
        seen=weight is not None and weight[2]<810 and bool(o.digest)
        if p=='release':
            b.confirm=o.ms
            b.final_ok=False
            f.release_frame=(o.digest,weight.copy() if seen else None)
            return move('reobserve',h.xyz,-.18,logrot(h.R),80,355,
                        [-.242,-.202,-.242,0.],head=(-.18,.99))
        previous,first=f.release_frame
        fresh=(b.confirm is not None and o.ms>b.confirm and previous!=o.digest and status=='achieved')
        if not fresh or not seen or not near(first,weight,4):
            return stop('release not confirmed by independent frames')
        if 'load' in b.evidence:
            load=b.evidence['load']['observation'].get('weight')
            if load is not None and load[2]-weight[2]>15:
                b.evidence['release']=dict(ms=o.ms,observation=dict(weight=weight,prior_ms=b.confirm))
        missing=sorted(set(GRAPH)-set(b.evidence))
        b.final_ok=b.assembled(o)
        if missing or not b.final_ok:
            return stop('release reobserved, assembly visible='+str(b.final_ok)+', missing='+','.join(missing))
        b.phase='verify_complete'
        return Request('submit','all operations evidenced and release reobserved',tuple(sorted(b.evidence)))
    if p=='press' and status=='timeout':
        # Contact on the housing can arrest the approach without a pad signal.
        left=o.hands['left']
        return move('clearance',left.xyz+[-18.,29.,77.],-.19,logrot(left.R),62,190,prod=(.204,0.,-.21,0.),side='left')
    if status!='achieved' and not (p=='rock' and status=='timeout'):return stop('presentation '+p+' '+status)
    if p=='fit_fast_isolate_finish_view':
        return move('clear',f.flange+[-220,189,180],-.16,[0,-.21,.06],128,240,prod=(.202,0.,-.21,0.),side='left')
    if p in ('clear','orbit','back','press','rock'):
        T=rotation([0,0,f.palm_yaw])
        name,off,rate={'clear':('orbit',[-78.,145.,102.],119),'orbit':('back',[-78.,108.,76.],61),'back':('press',[-78.,101.,47.],28),'press':('rock',[-78.,99.,32.5],11),'rock':('clearance',[-78.,127.,114.],68)}[p]
        return move(name,f.flange+T@off,-.19,[0.,0.,f.palm_yaw],rate,170,prod=(.204,.0,-.21,0.),side='left',head=(0.,.92))
    if p=='clearance':
        return move('away',f.flange+[-239.,187.,183.],-.19,[0.,-.27,0.],128,130,side='left')
    if p=='away':
        b.stage='rest'
        if b.assembled(o):
            f.pre_rest=(o.ms,{k:o.points[k].copy() for k in ('f1','f2','thumb')})
        return move('scan',h.xyz,-.19,logrot(h.R),93,2210)
    if p in ('scan','over'):
        if not getattr(f,'weight',[]):return stop('no visible load')
        f.pick=np.median(f.weight,axis=0)
        if p=='scan':
            if hasattr(f,'pre_rest') and b.assembled(o):
                start,ref=f.pre_rest
                clear=all(norm(hand.xyz-o.points['base'])>=155 and max(hand.flex)<=0 for hand in o.hands.values())
                if clear and o.ms-start>=2000 and all(norm(o.points[k]-v)<=3 for k,v in ref.items()):
                    b.evidence['rest']=dict(ms=o.ms,observation=dict(rest_ms=o.ms-start,reference=ref))
            b.stage='present'
            f.raise_mm=16.
            return move('over',f.pick+[0.,0.,130.])
        return move('edge',f.pick+[-22.,-2.,f.raise_mm],s=81)
    if p=='edge':return move('close',h.xyz,.041,s=15,d=250)
    if p=='close':return move('probe',h.xyz+[0,0,18],.041,s=33,d=145)
    if p in ('probe','lift','carry','lower'):
        print('pickup',h.load,h.flex,o.palms['right'],o.points.get('weight'))
        if min(max(h.load[:2]),h.load[2])<.10 and h.flex.min()>.034:return stop('regrasp load')
    if p=='probe':
        opts=[dict(clearance=85,method='low transit after short lift'),dict(clearance=108,method='lift over the assembly before crossing')]
        k=b.select(o,dict(task='Present the load to the assembled gripper from above. Check opposition, wrist drift and remaining clearance.',hand=h.xyz,pressure=h.load,block=f.pick,base=f.flange),opts) if b.select else 1
        f.clear=opts[k]['clearance']
        return move('lift',np.r_[h.xyz[:2],f.flange[2]+100+f.clear],.041,s=114)
    T=rotation([0.,0.,f.palm_yaw])
    center=f.flange+T@[-16.,-4.,101.+getattr(f,'raise_mm',14.)]
    r=[0.,0.,f.palm_yaw]
    close=[-.076,-.062,-.087,0.]
    if p=='lift':return move('carry',center+[0,0,f.clear],.041,r,125,190)
    if p=='carry':return move('lower',f.flange+T@[-8.,4.5,158.],.041,r,57,160)
    if p=='lower':return move('clamp',h.xyz,.041,r,14,328,close)
    if p=='clamp':return move('open',h.xyz,-.18,r,19,185,close)
    if p=='open':
        w=o.points.get('weight')
        if w is not None and w[2]>823 and norm(w-center)<18:
            b.evidence['present']=dict(ms=o.ms,observation=dict(weight=w))
        b.stage='load'
        return move('withdraw',h.xyz+[0.,0.,138],-.18,r,85,4400,[-.063,-.059,-.084,-.155])
    if p=='withdraw':
        w=o.points.get('weight')
        if w is not None and 'present' in b.evidence:
            prev=b.evidence['present']
            if (o.ms-prev['ms']>=2000 and norm(w-prev['observation']['weight'])<=4 and
                w[2]>823 and all(norm(hand.xyz-w)>75 for hand in o.hands.values())):
                b.evidence['load']=dict(ms=o.ms,observation=dict(weight=w,held_ms=o.ms-prev['ms']))
        b.stage='release'
        return move('unwind',h.xyz,-.18,r,80,520,[-.066,-.061,-.077,0.])
    if p=='unwind':return move('roll',h.xyz,-.18,r,80,30,[-.243,-.038,-.209,0.])
    if p=='roll':return move('release',h.xyz,-.18,r,80,1520,[-.242,-.202,-.242,0.])
    return stop('inspect load release')
