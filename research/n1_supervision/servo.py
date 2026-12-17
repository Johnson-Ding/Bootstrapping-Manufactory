"""Single physics writer, bounded measured pose servos, no scene lookup."""

import numpy as np
import torch

from goal_harness import cap, logrot, norm, rotation
from model import Lite
from pixel import pixel
from refine import PRECISION, Guard, Limits, Refine, pair
from station import SIDES, pressure
from whole import BodyIK


class Abort(Exception):
    pass


class Net:
    def __init__(self):
        torch.set_num_threads(1)
        self.m = Lite()
        self.m.load_state_dict(
            torch.load("best.pt", map_location="cpu", weights_only=True)
        )
        self.m.eval()
        self.buf = []
        self.last = None

    @torch.inference_mode()
    def __call__(self, p):
        if self.last is not p.images:
            self.last = p.images
            self.img = torch.from_numpy(pixel(*p.images)[None])
        self.buf = (
            self.buf + [np.r_[p.d.qpos[:33], pressure(p.mode, p.d)].astype("f")]
        )[-9:]
        self.state = np.stack([self.buf[0]] * (9 - len(self.buf)) + self.buf)
        if p.mode == "vision" and self.state[:, 33:].any():
            raise RuntimeError("unmasked touch history")
        return (
            self.m(self.img, torch.from_numpy(self.state[None]))[0, :3].numpy() * 0.001
        )


class Servo:
    def __init__(self, p, note, refine=True, limits=Limits()):
        self.p, self.note = p, note
        self.net = Net()
        self.refine = refine and p.mode == "fusion25"
        self.limits = limits
        self.guards = {s: Guard(limits) for s in SIDES}
        self.held = {}
        self.support = set()
        self.active = None
        self.trial = set()

    def brake(self):
        self.active = None
        self.p.d.ctrl[self.p.power] = 0.0

    def begin(self, a, points):
        s, op, k, v = a["hand"], a["op"], a["target"], a["args"]
        p = self.p
        h = p.hands()[s]
        self.local = Refine(self.refine)
        self.initial = h
        self.active = a
        self.start = p.ms
        self.ref = self.goal = h.xyz.copy()
        self.R = self.endR = h.R.copy()
        self.trim_start = p.d.ctrl[p.flex[s]].copy()
        self.near = 0
        self.prev_error = None
        self.stall = 0
        self.speed = 34 if op in PRECISION else 80 if op == "carry" else 145
        self.aux = {}
        self.duration = 100
        self.moving = op in ("move", "carry", "insert", "blade", "probe")
        self.ik = BodyIK(p.m, False, s)
        self.ik.stationary = True
        self.ik.left_goal = p.hands()["right" if s == "left" else "left"].xyz * 0.001
        self.ik.balance = True
        self.anchor = None
        self.visible = True
        self.unknown_since = None
        self.confirmed = 0
        self.fresh_contact = 0
        if op == "open":
            self.held.pop(s, None)
            self.support.discard(s)
            self.trial.discard(s)
            self.duration = 230
        elif op in ("grip", "support"):
            if op == "grip" and (k not in points or norm(h.xyz - points[k]) > 100):
                raise Abort("reobserve_grip")
            self.duration = 320
        elif op == "look":
            self.aux = dict(zip(p.head, v))
        elif op == "oppose":
            self.aux[p.m.actuator(s + "_yaw").id] = v[0]
        elif op in ("bend", "product", "load", "release"):
            product = (
                v
                if op in ("product", "load")
                else [-0.14] * 3 + [0.0]
                if op == "release"
                else [0.0, v[0], 0.0, 0.0]
            )
            self.aux = dict(zip(p.product, product))
            self.duration = 2300 if op == "load" else 420
        elif op == "drive":
            other = "left" if s == "right" else "right"
            if (
                s in self.trial
                or self.held.get(s) != "driver"
                or other not in self.support
                or k not in points
                or norm(h.xyz - points[k]) > 220
            ):
                raise Abort("inspect_drive")
            if p.mode == "fusion25" and (
                max(p.hands()[other].load) <= self.limits.contact or pair(h.load) < 0.12
            ):
                raise Abort("unsupported_tool")
            self.anchor = points[k]
            self.aux[p.power] = v[0]
            self.duration = v[1]
        elif op in ("wait", "rest"):
            self.duration = 2200 if op == "rest" else v[0]
        elif self.moving:
            if (
                op == "move"
                and s in self.held
                or op in ("carry", "blade")
                and s not in self.held
            ):
                raise Abort("grip_required_or_unexpected")
            if k != "self":
                if k not in points:
                    raise Abort("target_not_visible")
                self.anchor = points[k]
            self.goal = (h.xyz if self.anchor is None else self.anchor) + v[:3]
            if len(v) == 6 and v[3:] != [9, 9, 9]:
                self.endR = rotation(v[3:])
            if op == "blade":
                if self.held[s] != "scraper":
                    raise Abort("no_scraper")
                self.goal -= self.endR @ [236.0, 25.0, -67.0]
            if s in self.trial and norm(self.goal - h.xyz) > 36:
                raise Abort("short_trial_required")
            if not self.solve(self.goal, self.endR, True)[1]:
                raise Abort("unreachable")
            self.duration = 80
        else:
            raise Abort("unknown_action")
        self.direction = (self.goal - h.xyz) / max(0.001, norm(self.goal - h.xyz))
        self.limit = (
            2200
            + 1000 * norm(self.goal - h.xyz) / self.speed
            + 1100 * norm(logrot(self.endR @ h.R.T))
            + self.duration
        )
        self.note("started", action=a, goal=self.goal)

    def solve(self, xyz, R, preview):
        p = self.p
        q, err = self.ik.solve(p.d.qpos[:33], p.d.ctrl, xyz, R, np.zeros(3), preview)
        return q, err <= 0.00045 and np.isfinite(q).all()

    def check_view(self, points):
        if self.anchor is None:
            if self.active["op"] in PRECISION:
                self.visible = bool(points)
            return
        pos = points.get(self.active["target"])
        self.visible = pos is not None
        if not self.visible:
            if self.unknown_since is None:
                self.unknown_since = self.p.ms
            if self.p.ms - self.unknown_since >= 400 or self.active["op"] == "drive":
                raise Abort("occluded_reinspect")
        else:
            self.unknown_since = None
        if self.visible and norm(pos - self.anchor) > 12:
            raise Abort("target_moved")
        if self.visible:
            self.goal = self.goal + cap(pos - self.anchor, 0.4)
            self.anchor = pos

    def cycle(self):
        a = self.active
        s, op, v = a["hand"], a["op"], a["args"]
        p = self.p
        h = p.hands()[s]
        self.origin = p.d.ctrl.copy()
        goal = self.origin.copy()
        for i, x in self.aux.items():
            goal[i] = x
        idx = p.flex[s]
        residual = self.net(p)
        moving = self.moving
        lag = norm(self.ref - h.xyz)
        if op in ("grip", "support") and p.mode == "fusion25":
            paired = min(max(h.load[:2]), h.load[2]) > self.limits.opposed
            self.confirmed = (
                self.confirmed + 1
                if (paired if op == "grip" else max(h.load) > self.limits.contact)
                else 0
            )
        response = self.local.update(
            op,
            h,
            goal[idx],
            residual,
            self.direction,
            lag,
            self.visible,
            self.initial.load,
        )
        if response == "inspect":
            raise Abort("inspect_misalignment")
        if response or self.local.trim.any() or self.local.bias.any():
            self.note(
                "refine",
                mode=response or "trim",
                force=h.load,
                bias=self.local.bias,
                trim=self.local.trim,
                lag=lag,
            )
        if op in ("grip", "support", "open"):
            goal[idx] = -0.16 if op == "open" else v[0] + self.local.trim
            goal[idx] = np.clip(
                goal[idx], self.origin[idx] - 0.012, self.origin[idx] + 0.009
            )
        elif s in self.held:
            goal[idx] = self.trim_start + self.local.trim
        if moving or norm(self.local.bias) > 0.001:
            if response == "unload":
                self.ref = h.xyz - self.direction * 0.2
            else:
                aim = h.xyz + cap(
                    self.goal + self.local.bias - h.xyz, min(18.0, self.speed * 0.14)
                )
                self.ref = self.ref + cap(aim - self.ref, self.speed * 0.01)
            target = rotation(cap(logrot(self.endR @ h.R.T), 0.12)) @ h.R
            self.R = rotation(cap(logrot(target @ self.R.T), 0.010)) @ self.R
            if lag > 24:
                raise Abort("tracking")
            q, ok = self.solve(self.ref, self.R, False)
            if not ok:
                raise Abort("local_ik")
            act = self.ik.act
            diff = q - self.origin[act]
            goal[act] = self.origin[act] + diff * min(
                1.0, 0.03 / max(1e-9, max(abs(diff)))
            )
        if max(h.load) > self.limits.relieve:
            goal[idx] = np.minimum(goal[idx], self.origin[idx] - 0.006)
        # Bound relief on the passive arm as well. Do not infer support from stale flags.
        for other, peer in p.hands().items():
            if other != s and max(peer.load) > self.limits.relieve:
                ids = p.flex[other]
                goal[ids] = np.minimum(goal[ids], self.origin[ids] - 0.006)
        lo, hi = p.m.actuator_ctrlrange.T
        self.delta = np.clip(np.clip(goal, lo, hi) - self.origin, -0.03, 0.03)
        if op == "drive":
            self.delta[p.power] = goal[p.power] - self.origin[p.power]
        self.idx = 0
        self.note(
            "cycle",
            hand=s,
            load=h.load,
            flex=h.flex,
            xyz=h.xyz,
            delta=self.delta[idx],
            residual=residual,
        )
        err = norm(self.goal + self.local.bias - h.xyz) + 120 * norm(
            logrot(self.endR @ h.R.T)
        )
        if moving:
            if self.prev_error is None or err < self.prev_error - 0.3:
                self.prev_error = err
                self.stall = p.ms
            elif err > (8 if op == "carry" else 3) and p.ms - self.stall > 450:
                raise Abort("blocked")
        close = (
            not moving
            or err < 2.5
            or op == "carry"
            and err < 8
            and norm(h.xyz - self.goal) < 4.5
        )
        close = close and all(
            abs(self.origin[i] - x) < 0.005 for i, x in self.aux.items()
        )
        self.near = self.near + 10 if close and not response else 0
        if p.ms - self.start > self.limit:
            raise Abort("local_stall")

    def tick(self):
        if self.p.ms == self.start or self.idx == 10:
            self.cycle()
        self.idx += 1
        return self.origin + self.delta * (self.idx / 10)

    def guard(self):
        p = self.p
        if p.mode == "vision":
            return
        for side, f in zip(SIDES, pressure(p.mode, p.d).reshape(2, 3)):
            reason = self.guards[side].tick(f, side in self.held)
            if reason:
                if reason == "overload":
                    idx = p.flex[side]
                    p.d.ctrl[idx] = np.maximum(-0.25, p.d.ctrl[idx] - 0.025)
                    self.note("relief", hand=side, load=f, cmd=p.d.ctrl[idx])
                if reason == "lost":
                    self.held.pop(side, None)
                    self.trial.discard(side)
                raise Abort(reason + "_" + side)
            if self.active["op"] == "drive" and side in self.support and max(f) < 0.08:
                raise Abort("support_lost")

    def done(self, o):
        if self.near < self.duration or self.idx < 10:
            return False
        op, s, k = (self.active[x] for x in ("op", "hand", "target"))
        h = o.hands[s]
        if op in ("grip", "support"):
            visual = (
                o.palms[s].get(k, 0) > 10
                and np.max(np.abs(self.p.d.ctrl[self.p.flex[s]] - h.flex)) > 0.008
            )
            detected = (
                visual
                if self.p.mode == "vision"
                else (
                    min(max(h.load[:2]), h.load[2]) > self.limits.opposed
                    if op == "grip"
                    else max(h.load) > self.limits.contact
                )
            )
            if not detected or (self.p.mode == "fusion25" and self.confirmed < 3):
                raise Abort("unconfirmed_contact")
            if op == "support":
                self.support.add(s)
            else:
                self.held[s] = k
                self.trial.add(s)
        if op == "carry" and s in self.trial and h.xyz[2] - self.initial.xyz[2] >= 8:
            if self.p.mode == "vision" and o.palms[s].get(self.held[s], 0) < 10:
                self.held.pop(s, None)
                raise Abort("lost_" + s)
            self.trial.remove(s)
        self.brake()
        return True

    def unload(self, side, record_step):
        """Bounded protective reverse motion. No restoration of prior state or setpoints."""
        p = self.p
        idx = p.flex[side]
        h = p.hands()[side]
        direction = self.direction.copy() if self.ik.side == side else np.zeros(3)
        start = p.ms
        below = 0
        ref = h.xyz
        while p.ms - start < 450:
            f = p.hands()[side].load
            below = below + 1 if max(f) < min(2.0, self.limits.relieve * 0.5) else 0
            if below >= 10:
                break
            if (p.ms - start) % 10 == 0:
                origin = p.d.ctrl.copy()
                target = origin.copy()
                if max(f) > 0.1:
                    target[idx] = np.maximum(-0.24, origin[idx] - 0.008)
                if norm(direction) > 0.5 and max(f) > 2:
                    ref = ref - direction * 0.65
                    q, ok = self.solve(ref, h.R, False)
                    if ok:
                        target[self.ik.act] = q
                delta = np.clip(target - origin, -0.012, 0.012) / 10
            p.step(p.d.ctrl + delta)
            record_step()
        self.guards[side] = Guard(self.limits)
        self.note(
            "unloaded",
            hand=side,
            duration=p.ms - start,
            force=p.hands()[side].load,
            cleared=below >= 10,
        )
        return below >= 10
