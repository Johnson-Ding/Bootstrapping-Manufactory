"""One task, one physics state. The planner gets observations, never a plant handle."""

import time
from collections import Counter
from dataclasses import asdict, dataclass

import numpy as np
from .servo import Goal, System0, norm
from .transfer import CARRY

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
        self.times = Counter()
        self.rejected = set()
        self.started = clock()

    @staticmethod
    def wrist_key(g):
        # Head commands do not change the arm IK at this observation.
        return (g.side, *np.round([*g.xyz, *g.rot], 6))

    def log(self, event, **data):
        self.rec.note(self.io.steps, event, **data)

    def finish(self, reason):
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

    def plan(self):
        obs = self.boundary()
        if self.end:
            return
        before = clock()
        action = self.brain.decide(obs, self.last)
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
        g = action.goal
        g.validate()
        if g.force or g.keep or g.track or not (30 <= action.dwell <= g.timeout):
            raise ValueError("invalid servo mode or dwell")
        s = self.io.read(g.side)
        self.servo = System0(g, s)
        self.io.balanced = self.brain.stage in ("scrape", "remove") and min(g.grip) > 0
        self.io.transport = action.phase in CARRY and self.io.balanced
        self.zero = s.xyz.copy()
        self.line = np.asarray(g.xyz) - self.zero
        self.aux = self.io.validate_aux(g.aux)
        self.ok = 0
        self.seq += 1
        self.start = self.checked = self.io.steps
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
        if self.move is None:
            return self.plan()
        io, action = self.io, self.move
        g = action.goal
        k = io.steps - self.start
        if k == 0 and self.wrist_key(g) in self.rejected:
            self.log("reject", reason="repeated_failed_wrist", phase=action.phase, goal=asdict(g))
            return self.stop("cannot_continue", "repeated failed wrist target at unchanged state")
        # Inspect finished frames once, with their own synchronized wrist sample.
        obs = io.latest
        if obs is not None and obs.ms > self.checked:
            self.checked = obs.ms
            why = self.brain.monitor(obs, action)
            self.log("check", seq=self.seq, image=obs.ms, feedback=why)
            if why:
                return self.finish(why)
        s = io.read(g.side)
        ep, er, ef = self.servo.errors(s)
        along = np.clip((s.xyz - self.zero) @ self.line / max(self.line @ self.line, 1e-9), 0, 1)
        dev = norm(s.xyz - self.zero - self.line * along)
        if dev > g.corridor:
            return self.finish("replan")
        # A grasp can mechanically prevent the flex sensors reaching the setpoint.
        # Check commanded closure here, actual attachment in the planner.
        fingers = max(abs(ef)) < 0.018
        if min(g.grip) > 0:
            fingers = max(abs(self.servo.f - g.grip)) < 0.012
        aux_ok = all(abs(io.ctrl[j] - x) < 0.01 for j, x in self.aux.items())
        ok = norm(ep) <= g.tolerance and norm(er) < 0.025 and fingers and aux_ok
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
            feasible = io.control(g.side, p, R, f, self.aux, v, min(g.grip) > 0)
            self.times["control_s"] += clock() - before
            if not feasible:
                return self.finish("replan")
        before = clock()
        io.advance()
        self.rejected.clear()
        self.times["physics_record_s"] += clock() - before
        if io.steps % 200 == 0:
            err = norm(g.xyz - io.read(g.side).xyz)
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
        return self.end
