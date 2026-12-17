"""One Home controller. Its observations are estimates, never examiner receipts."""
from dataclasses import asdict
import numpy as np

from brain import Brain, GRAPH
from provenance import Journal, fingerprint
from runtime import Request

# Index by mounting position, even when the opposite screw is inserted first.
SEAT = {'seat0':0, 'seat1':1, 'seat2':3, 'seat3':2, 'seat4':4, 'seat5':5}
DRIVE = {'fit_tool_pair_drive':4, 'fit_tool_pair_next_forward':5,
         'fit_tool_f1_hold_forward':0, 'fit_tool_f1_hold_drive':1,
         'fit_tool_f2_hold_forward':2, 'fit_tool_f2_hold_drive':3}
FINAL = ('fit_load_return_clear','verify_complete','fit_final_view')
VIEWS = ((-.17,1.03),(-.30,.95),(-.08,.92),(-.23,1.11),(-.36,1.02),(0.,.97))


def clear(o):
    return all(max(s.load)<.10 for s in o.hands.values())


def opposed(s, g):
    return s.load[2]>.09 and (max(s.load[:2])>.09 or
                                min(np.asarray(g.grip[:2])-s.flex[:2])>.004)


class ProgramBrain(Brain):
    program_mode = True

    def __init__(self, seed, source, run=None):
        super().__init__(seed)
        self.journal = Journal(source, run)
        self.view_count = 0
        self.confirm_image = self.second_image = None
        self.pending = {}
        self.pad_event = None
        self.drive_start = None
        self.drive_end = None

    def decline(self, why):
        self.reason = why
        return Request('blocked', why, (self.phase, self.last_ms))

    def installed(self, run, ms):
        if (self.pad_event is not None or run != self.journal.tip.run or
                ms != self.last_ms or self.phase != 'fit_fast_escape' or
                'f2' not in self.evidence or 'link' not in self.evidence):
            raise ValueError('unexpected program installation')
        self.pad_event = dict(kind='program_install', run=run, installed_ms=ms)

    def sample(self, o, phase, stage):
        # All conditions below are based on completed commands, calibrated cameras
        # and hand feedback. Only offline replay can certify actual screw engagement.
        move = self.last_move
        if move is None or move.phase != phase:
            return
        g = move.goal
        h = o.hands[g.side]
        err = float(np.linalg.norm(h.xyz - np.asarray(g.xyz)))
        if err > g.tolerance or o.ms-self.start_ms < move.dwell:
            return
        def note(key, **extra):
            if key not in self.evidence:
                self.evidence[key] = dict(ms=o.ms, observation=dict(
                    phase=phase, frame=o.digest, tracking_mm=err,
                    load=h.load.copy(), flex=h.flex.copy(), **extra))

        # The service reports only its occurrence, never a pose or a score.
        if self.pad_event and 'pad' not in self.evidence and o.ms>self.pad_event['installed_ms']:
            note('pad', **self.pad_event)
        grasp = {'fit_mount_probe':'thumb','fit_recover_test':'f1',
                 'fit_stack_grasp_front':'f2','fit_fast_probe':stage}
        if phase in grasp and opposed(h,g):
            self.pending[grasp[phase]] = dict(grip_ms=o.ms, grip=h.load.copy())
        if phase in ('fit_fast_install','fit_fast_unwind_install') and stage in self.pending:
            if min(h.load[0],h.load[2])>.045:
                self.pending[stage].update(insert_ms=o.ms, loaded=h.load.copy())
        mounted = {'fit_mount_inspect':'thumb', 'fit_recover_observe':'f1',
                   'fit_stack_grasp_back':'f2'}
        if phase in mounted:
            k = mounted[phase]
            if k in self.pending and max(h.load)<.10 and (k!='thumb' or 'thumb_on_palm' in o.points):
                note(k, **self.pending[k])
        if phase in ('fit_fast_check','fit_fast_unwind_clear') and stage in SEAT:
            if 'insert_ms' in self.pending.get(stage,{}) and max(h.load)<.10:
                note('seat'+str(SEAT[stage]), **self.pending[stage])
        if self.drive_end and g.side=='right' and g.aux.get('power')==[0.] and opposed(h,g):
            i = self.drive_end['position']
            if stage=='tight'+str(i) and 'seat'+str(i) in self.evidence:
                note(stage, **self.drive_end)
            self.drive_end = None
        if phase.startswith('fit_fast_module_') and 'pad' in self.evidence:
            # The near-side probe loads the thumb flank. Compare encoder deviation
            # at identical grip, with the unloaded approach and release as controls.
            offset = float(h.flex[2]-g.grip[2])
            signal = g.aux['product'][1]
            if phase=='fit_fast_module_test':
                self.pending['baseline'] = offset
            if 'baseline' not in self.pending:
                return
            delta = offset-self.pending['baseline']
            if phase=='fit_fast_module_touch' and (delta>.003 or max(h.load)>.1):
                note('touch', thumb_delta=delta)
            if phase=='fit_fast_module_bend' and 'touch' in self.evidence and signal>.1 and delta>.002:
                note('bend', commanded=signal, thumb_delta=delta)
            if phase=='fit_fast_module_release' and 'bend' in self.evidence and abs(signal)<.01:
                if abs(delta)<abs(self.evidence['bend']['observation']['thumb_delta']):
                    note('straighten', commanded=signal, thumb_delta=delta)
        if phase=='fit_tool_f2_stow_rest' and clear(o) and all(k in self.evidence for k in GRAPH['rest']):
            note('rest', left=o.hands['left'].load.copy())
        w,base = o.points.get('weight'),o.points.get('palm_face')
        if phase=='fit_load_present' and opposed(h,g) and 'rest' in self.evidence:
            if w is not None and base is not None and np.linalg.norm(w-base-[0,0,134])<20:
                note('present', weight=w.copy())
        if phase in ('fit_load_test_observe','fit_load_test_balance') and 'present' in self.evidence:
            if clear(o) and w is not None and np.linalg.norm(w-self.evidence['present']['observation']['weight'])<8:
                if phase=='fit_load_test_observe':
                    self.pending['visible'] = o.ms
                elif o.ms-self.pending.get('visible',o.ms)>=2000:
                    note('load', weight=w.copy(), free_ms=self.pending['visible'])
        if phase in FINAL and clear(o) and w is not None and 795<w[2]<805 and 'load' in self.evidence:
            note('release', weight=w.copy())

    def finish_drive(self, o, phase, last):
        # A time limit during powered feed is not a completed goal. Retain the
        # actual feed and outcome until an independent, achieved power-off.
        self.drive_end = None
        h = o.hands['right']
        if not self.drive_start or last not in ('timeout','achieved'):
            return
        t,z = self.drive_start
        g = self.last_move.goal
        down = float(z-h.xyz[2])
        if (self.last_move.phase==phase and opposed(h,g) and g.aux['power'][0]>0
                and o.ms-t>=2000 and 1.0<down<4.0 and np.linalg.norm(h.xyz-g.xyz)<g.tolerance):
            self.drive_end = dict(position=DRIVE[phase], powered_ms=[t,o.ms], result=last,
                                  feed_mm=down, thumb_N=float(h.load[2]), drive_frame=o.digest)
        self.drive_start = None

    def final_view(self, o, last):
        missing = set(GRAPH)-set(self.evidence)
        if missing-{'release'}:
            return self.decline('missing live observations '+','.join(sorted(missing)))
        image = o.head_digest
        w = o.points.get('weight')
        visible = (bool(image) and not missing and self.assembled(o) and clear(o) and w is not None
                   and 795<w[2]<805 and np.linalg.norm(w-self.evidence['release']['observation']['weight'])<8)
        if self.confirm is not None:
            visible = (visible and self.phase=='verify_complete' and last=='achieved'
                       and o.ms-self.confirm>=300 and image!=self.confirm_image)
        if not visible or last!='achieved':
            self.confirm = self.confirm_image = self.second_image = None
            self.final_ok = False
            if self.view_count>=len(VIEWS):
                return self.decline('need a fresh view of palm, three mounts and returned block')
            head = VIEWS[self.view_count]
            self.view_count += 1
            return self.move(o,'fit_final_view',grip=-.175,dwell=360,
                             aux={'head':list(head)},watch='')
        self.held = self.loaded = False
        if self.confirm is None:
            self.confirm_image = image
        else:
            self.second_image = image
        return super().plan(o)

    def authorize(self, req, ms):
        if not super().authorize(req,ms):
            return False
        if req.kind!='submit':
            return True
        try:
            self.journal.check(self.evidence)
        except ValueError:
            return False
        return (self.journal.tip.ms==ms and ms-self.confirm>=300
                and bool(self.second_image and self.confirm_image)
                and self.confirm_image!=self.second_image and self.pad_event is not None
                and self.evidence['pad']['observation'].get('kind')=='program_install'
                and self.evidence['pad']['observation'].get('run')==self.journal.tip.run)

    def decide(self, o, last):
        self.journal.check(self.evidence)
        phase,stage = self.phase,self.stage
        self.last_ms = o.ms
        fresh = o.ms>self.journal.tip.ms and o.digest not in self.journal.frames
        packet = dict(stage=stage, sensor=fingerprint(o.summary()),
                      previous=fingerprint(asdict(self.last_move)) if self.last_move else None)
        if phase in DRIVE and fresh:
            self.finish_drive(o,phase,last)
        if last=='achieved' and fresh:
            self.sample(o,phase,stage)
        recorded = set(self.evidence)
        if phase in FINAL:
            action = self.final_view(o,last if fresh else 'stale')
        else:
            action = super().decide(o,last)
        if set(self.evidence)-recorded-{'scrape','remove','motor','link'}:
            raise ValueError('unexpected evidence source')
        if getattr(action,'phase',None) in DRIVE:
            self.drive_start = (o.ms, float(o.hands['right'].xyz[2]))
            self.drive_end = None
        new = {k:v for k,v in self.evidence.items() if k not in self.journal.ids}
        if not set(new)<=set(GRAPH):
            raise ValueError('unrecognized evidence')
        packet['action'] = fingerprint(asdict(action))
        self.journal.record(o.ms,o.digest,phase,last,packet,new)
        self.journal.check(self.evidence)
        if isinstance(action,Request) and action.kind=='blocked':
            self.reason = action.reason
        return action
