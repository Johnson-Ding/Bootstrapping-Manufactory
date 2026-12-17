"""One task, one physics state. The planner gets observations, never a plant handle."""

import time
from collections import Counter
from dataclasses import asdict, dataclass

import numpy as np
from goal_harness import Goal, System0, norm
from transfer import CARRY
from edge import PHASES,approaches

clock = time.monotonic


@dataclass(frozen=True)
class Move:
    phase: str
    goal: Goal
    dwell: int = 30
    watch: str = ""


@dataclass(frozen=True)
class Request:
    kind: str
    reason: str = ""
    evidence: tuple = ()


class Session:
    def __init__(self, io, rec, brain, commands=lambda: (), limit_ms=None, wall_s=None):
        self.io, self.rec, self.brain = io, rec, brain
        self.commands = commands
        self.limit_ms, self.wall_s = limit_ms, wall_s
        self.seq = 0
        self.move = self.last = self.end = None
        from feedback33 import History
        self.history=History(getattr(io,'mode','vision'))
        self.times = Counter()
        self.rejected = set()
        self.started = clock()
        self.prefetch=None

    @staticmethod
    def wrist_key(g):
        # Head commands do not change the arm IK at this observation.
        return (g.side, *np.round([*g.xyz, *g.rot], 6))

    def log(self, event, **data):
        self.rec.note(self.io.steps, event, **data)

    def refused(self, kind):
        self.history.active['refusal']=dict(at=kind,executed=self.io.steps>self.start,
            constraint=getattr(getattr(self.io,'body',None),'failure',None) or dict(reason='infeasible IK'))
        return self.finish('replan')

    def finish(self, reason):
        if self.history.active:
            g=self.move.goal
            history=self.history.sample(self.io.steps,g,self.io.read(g.side),reason)
            self.log("system0_result",seq=self.seq,history=history)
        self.log("return", seq=self.seq, reason=reason, elapsed=self.io.steps - self.start)
        if reason == "replan":
            self.rejected.add(self.wrist_key(self.move.goal))
        self.move = None
        self.last = reason

    def stop(self, reason, detail):
        if self.move:
            self.finish(reason)
        self.end = reason
        self.log(
            "end",
            reason=reason,
            detail=detail,
            stage=self.brain.stage,
            times=dict(self.times),
            total_s=clock() - self.started,
        )

    def poll(self):
        for raw in self.commands():
            if raw == "submit":
                self.request(Request(raw), "external")
            elif raw in ("stop", "cancel", "CANCEL", "SIGINT", "SIGTERM"):
                self.log(
                    "cancel", source=getattr(self.commands, "source", None) or "external", value=raw
                )
                self.stop("user_stop", raw)
                return
            else:
                self.log("input", source="external", value=raw, action="ignored")
        if self.limit_ms is not None and self.io.steps >= self.limit_ms:
            self.stop("explicit_limit", "simulation")
        elif self.wall_s is not None and clock() - self.started >= self.wall_s:
            self.stop("explicit_limit", "wall")
        elif self.io.fault:
            raise self.io.fault

    def request(self, req, source):
        valid = source == "policy" and bool(req.reason) and self.brain.authorize(req, self.io.steps)
        self.log(
            "request",
            source=source,
            kind=req.kind,
            reason=req.reason or None,
            stage=self.brain.stage,
            evidence=req.evidence,
            result="accepted" if valid else "rejected",
        )
        if valid:
            self.stop("completion_claim" if req.kind == "submit" else "cannot_continue", req.reason)
        elif source == "policy" and self.move is None:
            self.brain.reconsider()

    def boundary(self):
        # A final frame is needed for a new physical decision, never for each servo tick.
        self.io.capture()
        before = clock()
        while self.io.latest is None or self.io.latest.ms != self.io.steps:
            self.poll()
            if self.end:
                return
            self.io.wait()
        self.times["boundary_camera_s"] += clock() - before
        return self.io.latest

    def cancel_prefetch(self):
        if self.prefetch:
            worker,cancel,_,_=self.prefetch
            cancel.set()
            worker.join()
            self.prefetch=None

    def route_prefetch(self,obs):
        # One asynchronous advisory during withdrawal, no simulator or
        # recorder handle sent to the isolated inference process.
        import threading
        from pilot import choose
        self.cancel_prefetch()
        result={}
        cancel=threading.Event()
        stage=self.brain.stage
        telemetry=self.history.packet()
        def ask():
            result.update(choose(obs,stage,'stable grasp, plan side entry after clearing fixture',approaches(),cancel.is_set,telemetry))
        worker=threading.Thread(target=ask,daemon=True)
        self.prefetch=worker,cancel,obs,result
        worker.start()

    def high_level(self,obs,feedback,options):
        started=clock()
        from pilot import choose
        def cancelled():
            self.poll()
            return self.end is not None
        if self.prefetch and options==approaches():
            worker,cancel,old,result=self.prefetch
            # Current grasp signoff and swept-volume validation remain
            # mandatory. Reject changed targets and delayed prior grasps.
            if obs.ms-old.ms<6000 and 'link' in old.points and 'link' in obs.points and norm(old.points['link']-obs.points['link'])<18:
                while worker.is_alive() and not cancelled():worker.join(.05)
                self.cancel_prefetch()
                if result and not self.end:
                    self.times['model_block_s']+=clock()-started
                    self.log('policy',image=old.ms,rechecked=obs.ms,phase=self.brain.phase,feedback=feedback,**result)
                    return result['index']
            self.cancel_prefetch()
        if self.end:return 0
        result=choose(obs,self.brain.stage,feedback,options,cancelled,self.history.packet())
        self.times['model_block_s']+=clock()-started
        self.log('policy',image=obs.ms,phase=self.brain.phase,feedback=feedback,**result)
        return result['index']

    def plan(self):
        obs = self.boundary()
        if self.end:
            return
        before = clock()
        if hasattr(self.brain,'journal'):
            record=self.brain.journal.capture(self.brain,obs,self.last)
            if record:self.log('task_observation',record=record)
        action = self.brain.decide(obs, self.last)
        if self.end:return
        self.times["decision_s"] += clock() - before
        self.log(
            "observe",
            image=obs.ms,
            stage=self.brain.stage,
            reason=self.last,
            observation=obs.summary(),
            evidence=self.brain.evidence,
            recovery=getattr(self.brain, "recovery", None),
        )
        if isinstance(action, Request):
            return self.request(action, "policy")
        if action == "submit":
            return self.request(Request("submit"), "policy")
        if action.phase=='fit_link_pinpadprogram':
            self.install_fixture()
            self.brain.installed_ms=obs.ms
        if getattr(self.brain,'select',None) and action.phase=='clear_rest':
            self.route_prefetch(obs)
        g = action.goal
        g.validate()
        if g.force or g.keep or g.track or not (30 <= action.dwell <= g.timeout):
            raise ValueError("invalid servo mode or dwell")
        s = self.io.read(g.side)
        self.servo = System0(g, s)
        self.io.balanced = self.brain.stage in ("scrape", "remove") and min(g.grip) > 0
        self.io.edge=getattr(self.brain,'edge',None) if action.phase in PHASES else None
        self.io.active_side=g.side
        self.io.balance=(self.brain.stage in ('seat0','seat1','seat2','seat3') and action.phase.startswith('fit_fast_')) or action.phase.startswith('fit_rescue_case') or action.phase in ('fit_rescue_clear','fit_rescue_view','fit_rescue_view2') or action.phase.startswith('fit_link_pinpadshoe') and (action.phase.endswith(('gate','across','over','seat','hold')) or 'digit' in action.phase)
        if action.phase.startswith(('fit_tool_pair','fit_tool_f1_hold')) or action.phase=='fit_fast_escape':
            from dual import PairedIK
            if not isinstance(getattr(self.io,'body',None),PairedIK) or self.io.body.side!=g.side:
                other=obs.hands['right' if g.side=='left' else 'left']
                self.io.body=PairedIK(self.io.m,g.side,(other.xyz + np.array([0.,0.,-1.52 if action.phase=='fit_tool_f1_hold_drive' else -.45 if action.phase in ('fit_tool_f1_hold_forward','fit_tool_pair_fit','fit_tool_pair_next_forward','fit_tool_pair_next_align') else 0.]),other.R))
            if self.brain.stage in ('tight0','tight1') and action.phase.startswith('fit_tool_f1_hold'):
                self.io.body.clearance=163.
                self.io.body.staged=True
        if action.phase.startswith('fit_fast_unwind'):
            from dual import PairedIK
            if not isinstance(getattr(self.io,'body',None),PairedIK):
                hand=obs.hands['right']
                self.io.body=PairedIK(self.io.m,g.side,(hand.xyz.copy(),hand.R.copy()))
                self.io.body.W[12]=15.
        if action.phase=='fit_fast_payload_scan':
            from whole import BodyIK
            self.io.body=BodyIK(self.io.m,False,'right')
            self.io.body.left_goal=obs.hands['left'].xyz*.001
        if action.phase=='fit_fast_gate':
            from whole import BodyIK
            self.io.body=BodyIK(self.io.m,False,'left')
            self.io.body.left_goal=obs.hands['right'].xyz*.001+[-.064,-.012,.018]
        self.io.mounting=action.phase.startswith(('fit_mount_','fit_tool_')) and g.side=='right'
        if action.phase=='fit_fast_out' and hasattr(self.io,'body'):
            if self.brain.stage in ('seat0','seat1','seat2','seat3'):
                self.io.body.left_goal=obs.hands['right'].xyz*.001
            elif self.brain.stage=='seat5':
                from whole import BodyIK
                self.io.body=BodyIK(self.io.m,False,'left')
                self.io.body.left_goal=obs.hands['right'].xyz*.001+[-.095,-.04,.005]
            else:self.io.body.left_goal=obs.hands['right'].xyz*.001+[-.145,-.078,.067]
        if action.phase=='fit_fast_in' and self.brain.stage=='seat5':
            self.io.body.stationary=True
        if self.brain.stage in ('seat0','seat1','seat2','seat3') and action.phase in ('fit_fast_high','fit_fast_swivel'):
            if not hasattr(self.io,'body'):
                from whole import BodyIK
                self.io.body=BodyIK(self.io.m,False,'left')
            self.io.body.left_goal=np.array([.275,-.28,1.125])
            self.io.body.stationary=True
        if action.phase in ('fit_rescue_gate','fit_fast_plate_out','fit_fast_isolate_finish_search'):
            from whole import BodyIK
            self.io.body=BodyIK(self.io.m,False,'left')
            self.io.body.left_goal=obs.hands['right'].xyz*.001+[-.013,.31,-.061]
        self.io.precision=action.phase.startswith(('fit_link_pin','fit_fast_','fit_rescue_'))
        if action.phase not in ('fit_link_pinroll','fit_link_pinpush','fit_link_pinprobe','fit_link_pinback','fit_link_pinpress','fit_link_pinfinish'):self.fine=np.zeros(3)
        self.io.yoke_hold=action.phase in ('fit_link_lift','fit_link_back','fit_link_tray','fit_link_upright','fit_link_hold','fit_link_probe','fit_link_preseat','fit_link_guide','fit_link_seat','fit_link_check','fit_link_down','fit_link_unload','fit_link_reseat')
        self.io.open_lower={'clear':.00,'sweep':.0,'tilt':.0}.get(getattr(self.brain,'lane','clear'),.065) if action.phase in ('fit_link_seat','fit_link_check','fit_link_down') else 0.
        if getattr(self.io,'yoke_hold',False) and action.phase=='fit_link_lift' and hasattr(self.io,'ctrl'):
            self.io.yoke_origin=self.io.ctrl[self.io.flex['left']].copy()

        self.io.coordinated=bool(self.io.edge) or action.phase.startswith(('receive_','fit_'))
        self.io.grasp_ref=self.brain.guard.reference.copy() if self.io.edge else None
        self.io.transport = (action.phase in CARRY or bool(self.io.edge)) and self.io.balanced
        self.zero = s.xyz.copy()
        self.line = np.asarray(g.xyz) - self.zero
        self.aux = self.io.validate_aux(g.aux)
        self.ok = 0
        self.seq += 1
        self.start = self.checked = self.io.steps
        self.thread_feed = 0.
        self.history.start(self.io.steps,action.phase,g,s)
        self.move = action
        self.log(
            "decision",
            seq=self.seq,
            goal=asdict(g),
            phase=action.phase,
            stage=self.brain.stage,
            watch=action.watch,
            dwell=action.dwell,
        )

    def tick(self):
        self.poll()
        if self.end:
            return
        if getattr(self.brain,'select',None) and self.io.steps%50==0:
            from pilot import log_cleanup
            log_cleanup(self.log)
        if self.move is None:
            return self.plan()
        io, action = self.io, self.move
        g = action.goal
        k = io.steps - self.start
        if k == 0 and self.wrist_key(g) in self.rejected:
            self.log("reject", reason="repeated_failed_wrist", phase=action.phase, goal=asdict(g))
            return self.stop("cannot_continue", "repeated failed wrist target at unchanged state")
        edge=getattr(io,'edge',None)
        if not k and action.phase.startswith(('receive_','fit_')) and not io.body_command(np.asarray(g.xyz),self.servo.goal_R):
            return self.refused('IK preview')
        if edge and not k:
            self.log('edge',target=edge.target.tolist(),offset=edge.offset.tolist(),seen=edge.seen)
            if not io.body_command(np.asarray(g.xyz),self.servo.goal_R):
                return self.refused('edge IK preview')
        # Inspect finished frames once, with their own synchronized wrist sample.
        obs = io.latest
        if obs is not None and obs.ms > self.checked:
            self.checked = obs.ms
            why = self.brain.monitor(obs, action)
            self.log("check", seq=self.seq, image=obs.ms, feedback=why)
            if action.phase.startswith('fit_link_pin'):
                hh=obs.hands[g.side]
                self.log('pin_sample',image=obs.ms,phase=action.phase,xyz=hh.xyz,flex=hh.flex,loads=hh.load,gold=obs.palms[g.side].get('pin',0))
            if why:
                return self.finish(why)
            if edge:
                edge.update(obs)
                if obs.ms-edge.seen>1900:return self.finish("edge_hidden")
                p,r=edge.pose()
                from goal_harness import rotation
                R=rotation(r)
                if not edge.sweep(io.read(g.side),p,R):return self.finish("replan")
                self.log('edge_update',image=obs.ms,seen=edge.seen,offset=edge.offset,xyz=p,rot=r)
                g.xyz[:]=p.tolist()
                g.rot[:]=r.tolist()
                self.servo.goal_R=R
                self.ok=0
        s = io.read(g.side)
        ep, er, ef = self.servo.errors(s)
        along = np.clip((s.xyz - self.zero) @ self.line / max(self.line @ self.line, 1e-9), 0, 1)
        dev = norm(s.xyz - self.zero - self.line * along)
        if dev > g.corridor:
            return self.finish("replan")
        # A grasp can mechanically prevent the flex sensors reaching the setpoint.
        # Check commanded closure here, actual attachment in the planner.
        fingers = max(abs(ef)) < 0.018
        opposed_case=action.phase.startswith('fit_rescue_case') and g.grip[0]>-.1 and min(s.load[0],s.load[2])>.25
        load_opposed=action.phase.startswith('fit_fast_payload_') and g.grip[1]>0 and min(s.load[1:])>.25
        if load_opposed or action.phase.startswith('fit_fast_plate_') and g.grip[0]>-.1 and min(s.load)>.1 or min(g.grip) > 0 or (action.phase.startswith('fit_fast_isolate') and g.grip[0]>-.10 and min(s.load[0],s.load[2])>.25) or opposed_case or (action.phase.startswith("fit_rescue_") and max(g.grip)>0) or (action.phase.startswith('fit_link_pinpadshoe') and min(s.load[0],s.load[2])>.25 and action.phase.endswith(('grip','up','lift','carry','over','gate','across','seat'))):
            fingers = max(abs(self.servo.f - g.grip)) < 0.012
        aux_ok = all(abs(io.ctrl[j] - x) < 0.01 for j, x in self.aux.items())
        ok = norm(ep) <= g.tolerance and norm(er) < 0.025 and fingers and aux_ok
        if action.phase in ('fit_link_pinpair','fit_link_pinprobe','fit_link_pinback','fit_link_pinpress','fit_link_pinfinish'):
            if action.phase!='fit_link_pinpair' and k>max(650.,1000.*norm(self.line)/g.speed+520.) and norm(ep)>.85:
                return self.finish('jam')
            ok=ok and norm(ep)<.53
        self.ok = self.ok + 1 if ok else 0
        # Dwell is elapsed time between samples, not the number of samples.
        if self.ok > action.dwell:
            # A drop may occur after the final periodic camera check.
            # Use the same boundary observation the next plan will consume.
            if action.watch == "scraper" and self.checked < io.steps:
                final = self.boundary()
                if self.end:
                    return
                why = self.brain.monitor(final, action)
                self.log("check", seq=self.seq, image=final.ms, feedback=why)
                if why:
                    return self.finish(why)
            return self.finish("achieved")
        if k >= g.timeout:
            return self.finish("timeout")
        if (
            k == 0
            and action.phase in ("scan", "free_wrist", "clear_neck", "disengage")
            and hasattr(io, "reachable")
        ):
            if not io.reachable(g.side, g.xyz, self.servo.goal_R):
                return self.finish("replan")
        if k % 10 == 0:
            before = clock()
            v = io.residual()
            self.times["network_s"] += clock() - before
            before = clock()
            p, R, f = self.servo.servo(s, v)
            if action.phase in ('fit_link_pinstart','fit_link_pinroll','fit_link_pindock','fit_link_pinpush'):
                # Keep the nail on the same plane while the arm extends.
                mask=np.zeros(3,dtype=bool)
                mask[2]=True
                if abs(ep[2])<6:
                    self.fine=np.clip(self.fine+.012*np.clip(ep,-3,3)*mask,-6.,6.)
                p=p+self.fine
            if action.phase in ('fit_link_pinpair','fit_link_pinprobe','fit_link_pinback','fit_link_pinpress','fit_link_pinfinish'):
                if norm(ep)<4.:
                    self.fine=np.clip(self.fine+np.clip(.04*ep,-.075,.075),-5.,5.)
                p=p+self.fine
            if action.phase in ('fit_tool_pair_drive','fit_tool_pair_next_forward') and s.load[2]>.22:
                # Predict advance from thread lead, commanded speed and the
                # measured axial lag of the holding wrist. No tool encoder.
                rpm = max(0., float(g.aux['power'][0]))
                if s.xyz[2]-g.xyz[2]<1.37 and max(s.load)<5.:
                    self.thread_feed=min(.94,self.thread_feed+.000796*rpm*.49)
                p=p-[0,0,self.thread_feed]
            aux=self.aux
            if action.phase=='fit_fast_payload_withdraw':
                # Limit the slew of the product servos while the loose bases
                # take up the weight. Keep all validated end points unchanged.
                aux=aux.copy()
                for name in ('product_f1_flex','product_f2_flex','product_thumb_flex'):
                    j=io.m.actuator(name).id
                    if j in aux:aux[j]=io.ctrl[j]+np.clip(aux[j]-io.ctrl[j],-.000045,.000045)
            feasible = io.control(g.side, p, R, f, aux, v, min(g.grip) > 0)
            self.history.control(io.steps,getattr(io,'cached',None),p,R,f,v,
                getattr(io,'finger_command',f),self.servo.correction,feasible)
            self.times["control_s"] += clock() - before
            if not feasible:
                return self.refused('servo')
        before = clock()
        io.advance()
        self.rejected.clear()
        self.times["physics_record_s"] += clock() - before
        if io.steps % 200 == 0:
            sample=io.read(g.side)
            self.history.sample(io.steps,g,sample)
            err = norm(g.xyz - sample.xyz)
            self.servo.correction = 1.0 if err < 5 else 1.0 + min(0.15, dev * 0.01)
            io.capture()
            self.log(
                "progress",
                seq=self.seq,
                mm=err,
                cross_mm=dev,
                image=io.latest.ms if io.latest else None,
            )

    def run(self):
        try:
            while self.end is None:
                self.tick()
        except KeyboardInterrupt:
            self.log("cancel", source="signal", value="SIGINT")
            self.stop("user_stop", "SIGINT")
        except Exception as exc:
            self.stop("infrastructure", repr(exc))
            raise
        self.cancel_prefetch()
        return self.end
