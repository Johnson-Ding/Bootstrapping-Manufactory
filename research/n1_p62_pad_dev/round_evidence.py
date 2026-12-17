"""Per-round sensor journal. No simulator state, score or synthetic credits."""
from copy import deepcopy
import numpy as np

class Journal:
    def __init__(self):
        self.latest={}
        self.powered={}
        self.last=-1

    def capture(self,b,o,status):
        if o.ms<=self.last or not status or not getattr(o,'digest',''):
            return
        self.last=o.ms
        p=b.phase
        key=b.stage
        if p.startswith('fit_fast_payload_'):
            action=p.removeprefix('fit_fast_payload_')
            key=('release' if action in ('release','roll','unwind','reobserve') else
                 'load' if action in ('withdraw','open','clamp') else
                 'rest' if action in ('clear','orbit','back','press','rock','clearance','away','scan') else 'present')
        elif p.startswith('fit_fast_isolate_finish_'):
            key={'bend':'bend','straight':'straighten','hold':'touch','view':'f2'}.get(p.split('_')[-1],'f2')
        elif p=='fit_fast_plate_check':
            key='f2'
        # These indicate attempted work and measured outcomes, never adjudication.
        r=dict(ms=o.ms,digest=o.digest,stage=key,phase=p,status=status,
               visible={k:np.asarray(v).tolist() for k,v in o.points.items()
                        if k in ('weight','link','pad','pin','base','f1','f2','thumb','fixture_rim','driver_axis')},
               hands={k:dict(xyz=h.xyz.tolist(),flex=h.flex.tolist(),load=h.load.tolist())
                      for k,h in o.hands.items()})
        if b.last_move and b.last_move.phase==p:
            g=b.last_move.goal
            r.update(side=g.side,target=g.xyz,aux=deepcopy(g.aux))
        self.latest[key]=r
        self.confirm_visible(b,o,r)
        return r

    def resume(self,b,actions,start,cut):
        # Only called after authenticating the parent hash and replaying its cut.
        # An absent record remains absent. Never carry a submission handshake.
        b.confirm=None
        b.final_ok=False
        for t,event,r in actions:
            if not start<=t<=cut:continue
            if event=='task_observation' and t==r['ms'] and r['digest'] and t>=self.last:
                self.latest[r['stage']]=deepcopy(r)
                self.last=t
            if event=='proof' and t==r['image'] and r['digest']:
                if any(v['ms']>t for v in r['evidence'].values()):
                    raise ValueError('future evidence')
                b.evidence=deepcopy(r['evidence'])
                b.seated={int(k[-1]):np.array(v['observation']['position']) for k,v in b.evidence.items()
                          if k.startswith('seat') and 'position' in v['observation']}

    def confirm_visible(self,b,o,r):
        # Conservative online equivalents of the ordinary Brain inspection
        # checks. A commanded move or a time interval alone is never proof.
        from brain import near,MOUNTS,SHOES
        from goal_harness import rotation
        p=o.points
        phase=r['phase']
        if not phase.startswith('fit_') or r['status']!='achieved':return
        def record(k,**data):
            b.evidence[k]=dict(ms=o.ms,digest=o.digest,observation=data)
        mount=getattr(b.fit,'mount',None)
        if mount is not None and phase in ('fit_link_view','fit_link_pinreview'):
            bore=mount+[0,0,43]
            if near(p.get('link'),bore,4):
                record('link',position=p['link'],destination=bore)
            if phase=='fit_link_pinreview' and 'link' in b.evidence and near(p.get('pin'),bore,4):
                record('pin',position=p['pin'],destination=bore)
        if 'pad' in p and 'f2' in p:
            relative=p['pad']-p['f2']
            if phase=='fit_link_pinpadprogram' and getattr(b,'installed_ms',o.ms)<o.ms:
                if near(relative,np.array([0,-17.33,99.45]),4):
                    record('pad',program=True,manual=False,position=p['pad'],installed_ms=b.installed_ms)
            if phase in ('fit_link_pinpadprogram','fit_fast_isolate_finish_hold'):
                self.reference=relative.copy()
            if hasattr(self,'reference'):
                delta=np.linalg.norm(relative-self.reference)
                if phase.endswith('bend') and delta>6:
                    record('bend',motion_mm=delta)
                if phase.endswith('straight') and 'bend' in b.evidence and delta<4:
                    record('straighten',motion_mm=delta)
            if phase.endswith(('bend','hold','touch')):
                for side,hand in o.hands.items():
                    if near(hand.xyz,p['pad'],15) and max(hand.load)>.25 and o.palms[side].get('pad',0)>=6:
                        record('touch',tcp=hand.xyz,pad=p['pad'],load=hand.load)
        rim=p.get('fixture_rim')
        base=rim[:3] if rim is not None else p.get('base')
        if base is None:return
        R=rotation([0,0,rim[3] if rim is not None else 0])
        for name in SHOES:
            dest=base+R@MOUNTS[name]
            if near(p.get(name),dest,4):
                record(name,position=p[name],destination=dest)
        key=r['stage']
        if not key.startswith(('seat','tight')):return
        i=int(key[-1])
        screw=base+R@(np.array(MOUNTS[SHOES[i//2]])+
                      [19.5*(1 if i%2 else -1),14*(1 if i%2 else -1),10.5])
        head=b.screw_at(o,screw)
        if key.startswith('seat') and phase.endswith(('check','away','return')) and near(head,screw,4):
            b.seated[i]=head.copy()
            record(key,position=head,destination=screw)
        if key.startswith('tight') and i in b.seated:
            if r.get('aux',{}).get('power',[0])[0]>0:
                self.powered[key]=o.ms-b.start_ms
            before=b.seated[i]
            duration=self.powered.get(key,0)
            if (phase.endswith(('withdraw','retreat','free','up','off')) and duration>=3400
                    and near(head,before,3) and 1.5<=before[2]-head[2]<=2.5):
                record(key,feed_mm=before[2]-head[2],head=head,powered_ms=duration)
