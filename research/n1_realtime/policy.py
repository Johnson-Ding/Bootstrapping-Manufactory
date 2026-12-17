"""Astra skill executor. No plant, equality, or examiner access."""

import numpy as np

from goal_harness import logrot, norm, rotation
from limits import OPPOSED, RELIEVE, STOP
from optics import COLORS, locate
from supervisor import OPS

GRIP = [-0.065, -0.065, -0.035]
OPEN = -0.19
WEIGHT = [-0.063, -0.063, -0.045]


class Recover(Exception):
    pass


class Brain:
    def __init__(self, port, servo, challenge=False):
        self.port = port
        self.s = servo
        self.held = {}
        self.mem = {}
        self.phase = "home"
        self.history = []
        self.challenge = challenge
        self.retry = 0
        self.recent = []
        self.tasks = OPS.copy()
        self.plan = []
        self.scans = {}
        self.last = None
        self.executing = False
        self.high = 0

    def packet(self, idle):
        o = self.last
        return dict(
            image_ms=o.image_ms,
            head_xy_at_supply_height=o.visible,
            ms=o.ms,
            idle=idle,
            active=self.phase,
            pending=self.tasks,
            plan=self.plan,
            held=self.held,
            mm=self.mem,
            retries=self.retry,
            recent=self.recent[-3:],
            receipts=o.receipts,
            frame=o.sha,
            pressure=o.load.tolist(),
            joints=o.q.tolist(),
            tcp=[p.tolist() for p, _ in self.s.fk(o.q)],
            history=self.history,
        )

    def contact(self, i):
        a = self.last.load[i]
        return a[2] > OPPOSED and max(a[:2]) > OPPOSED

    def go(
        self,
        i,
        p=None,
        g=None,
        speed=165,
        wait=300,
        r=(0, 0, 0),
        other=None,
        watch=True,
    ):
        s = self.s
        if other is not None:
            s.target[1 - i] = (np.array(other), np.eye(3))
        if p is not None:
            s.target[i] = (np.array(p), rotation(r))
        if g is not None:
            s.grip[i] = g
        self.port.note(
            "target", hand=i, phase=self.phase, p=p, r=r, g=g, speed=speed, wait=wait
        )
        ok = lost = 0
        best = np.inf
        for t in range(3000):
            o = self.last
            self.last = o = self.port.advance(s.tick(o.q, o.load, speed, o.residual))
            fk = s.fk(o.q)
            err = max(
                norm(x - fk[j][0]) + 50 * norm(logrot(A @ fk[j][1].T))
                for j, (x, A) in s.target.items()
            )
            if err < best - 0.3:
                best = err
                fresh = t
            ok = ok + 10 if err < 0.9 or (err < 2.5 and t - fresh > 60) else 0
            if watch:
                lost = lost + 10 if any(not self.contact(k) for k in self.held) else 0
                if lost >= 80:
                    raise Recover("lost grasp")
                if self.port.override:
                    raise Recover(self.port.override)
                self.high = self.high + 1 if o.load.max() > RELIEVE else 0
                if o.load.max() >= STOP or self.high >= 10:
                    raise Recover("overload")
            if ok >= wait:
                break
            if t - fresh > 120 and err >= 2.5:
                raise Recover(f"blocked {err:.2f} mm")
        else:
            raise Recover("servo stall")
        self.recent.append(
            dict(ms=o.ms, error=round(err, 2), load=o.load.round(2).tolist())
        )
        self.port.note("arrived", **self.recent[-1])

    def see(self, i, n, nom, z):
        if self.last.ms - self.last.image_ms > 450:
            raise Recover("camera stale " + n)
        cam = self.last.cams[1 + i]
        p = locate(cam, COLORS[n], z)
        if p is None or norm(p - nom) > 90:
            p = locate(self.last.cams[0], COLORS[n], z)
        if p is None or norm(p - nom) > 110:
            raise Recover("missing " + n)
        self.scans[n] = 0
        self.mem[n] = p.tolist()
        self.port.note(
            "visual", part=n, xy=p, frame=self.last.sha, observed=self.last.image_ms
        )
        # Below one pixel, keep the fixture centre instead of chasing quantisation.
        return np.array(nom) if norm(p - nom) < 1.35 else p

    def find(self, i, n, nom, z, high):
        hint = np.array(self.mem.get(n, nom))
        # Search around the last seen grasp at different yaw angles after occlusion.
        nscan = self.scans.get(n, 0)
        if nscan:
            dx, dy = [(-42, 0), (42, 0), (0, 40), (0, -40), (0, 0)][(nscan - 1) % 5]
            self.go(
                i,
                [hint[0] + dx, hint[1] + dy, high],
                r=[0, -0.11, 0.18 * (-1) ** nscan],
            )
        else:
            self.go(i, [*hint, high])
        self.scans[n] = nscan + 1
        return self.see(i, n, hint, z)

    def close(self, i, n, g=GRIP, wait=300):
        self.go(i, g=g, wait=wait)
        if not self.contact(i):
            raise Recover("empty " + n)
        self.held[i] = n
        self.port.note("grasp", part=n, hand=i)

    def open(self, i):
        self.held.pop(i, None)
        self.go(i, g=OPEN)

    def acquire(self):
        p = self.find(1, "knife", [348, 42], 928.7, 988)
        if self.challenge == "block":
            self.challenge = "drop"
            self.go(1, [*p, 893], speed=65)
        self.go(1, [*p, 922], speed=70)
        self.close(1, "knife", wait=400)
        self.go(1, [*p, 925], speed=35)
        if self.challenge == "drop":
            self.challenge = False
            self.go(1, g=OPEN)

    def scrape(self):
        self.go(1, [581, 42, 925], speed=105)
        self.go(1, [581, 95, 925], speed=80)

    def extract(self):
        self.go(1, [250, 95, 925], speed=95)
        self.go(1, [365, 95, 924], speed=100)
        self.go(1, [365, 46, 924], speed=100)
        self.open(1)
        self.go(1, [365, 46, 1020])

    def seat(self, i, n, xyz, r=(0, 0, 0), speed=26):
        self.go(i, xyz, speed=speed, r=r)
        if n not in self.last.receipts:
            self.go(i, np.array(xyz) - [0, 0, 0.65], speed=12, r=r)
        if n not in self.last.receipts:
            raise Recover("missing snap " + n)

    def seat_link(self):
        p = self.find(1, "print", [555, 150], 924.7, 1010)
        self.go(1, [*p, 918], speed=95)
        self.close(1, "print")
        self.go(1, [*p, 1000], speed=90)
        self.go(1, [476.5, -46, 1000])
        self.go(1, [476.5, -46, 888], speed=80)
        self.seat(1, "link", [476.5, -46, 874.45], speed=25)

    def brace(self):
        if 1 not in self.held:
            p = self.find(1, "module", [477, -46], 881.2, 980)
            self.go(1, [*p, 874.5], speed=80)
            self.close(1, "print")
        p = self.see(0, "palm", np.array([373, -321]), 860.2)
        self.go(0, [*p, 853.5], speed=110)
        self.close(0, "palm")

    def seat_f2(self):
        self.go(1, [476.5, -46, 950], speed=60)
        self.go(1, [571, -113, 950], speed=90)
        self.go(1, [571, -113, 935], speed=40)
        self.seat(1, "BH_f2", [571, -113, 922], speed=22)
        self.open(1)
        self.go(1, [571, -113, 1000], speed=75)
        self.go(1, [520, 125, 1000])
        self.open(0)
        self.go(0, [373, -321, 990])

    def digit(self, n, nom, dest, r):
        p = self.find(0, n, nom, 846.2, 975)
        self.go(0, [*p, 839.5], speed=90)
        self.close(0, n)
        self.go(0, [*p, 974], speed=88)
        self.go(0, [*dest, 974], r=r)
        self.go(0, [*dest, 902], speed=88, r=r)
        self.seat(0, "BH_" + n, [*dest, 887.7], r)
        self.open(0)
        self.go(0, [*dest, 975])

    def f1(self):
        self.digit("f1", [464, -516], [375, -113], [0, -0.065, 0])

    def thumb(self):
        self.digit("thumb", [625, -400], [485, -274], [0.12, 0, 0])

    def present(self):
        self.s.prod[:] = [0, -0.245, -0.245, -0.245]
        self.go(0, [361, -448, 982], wait=2240)
        p = self.see(0, "block", np.array([361, -448]), 820.2)
        self.go(0, [*p, 830], speed=85)
        self.close(0, "block", WEIGHT)
        self.go(0, [*p, 870], speed=46)
        self.go(0, [*p, 1040], speed=115)
        self.go(0, [485, -149, 1040])
        self.go(0, [485, -149, 997], speed=50)

    def load(self):
        self.s.prod[:] = [0, -0.068, -0.068, -0.145]
        self.go(0, wait=260)
        self.s.prod[:] = [0, -0.046, -0.026, -0.088]
        self.held.pop(0, None)
        self.go(0, g=[-0.08, -0.08, -0.079])
        self.open(0)
        self.go(0, [485, -149, 1080], wait=3200)

    def release(self):
        self.go(0, [485, -151, 997], speed=60)
        self.close(0, "block", WEIGHT)
        self.s.prod[:] = [0, -0.21, -0.21, -0.21]
        self.go(0, wait=380)
        self.go(0, [485, -151, 1040], speed=78)
        self.go(0, [361, -448, 1040])
        self.go(0, [361, -448, 833], speed=99)
        self.open(0)
        self.go(0, [361, -448, 990], wait=650)

    def recover(self, why):
        self.retry += 1
        self.plan.clear()
        self.port.invalidate()
        self.port.note("recover", phase=self.phase, reason=why, held=self.held)
        i = int(self.phase in OPS[:4] or self.phase == "seat_f2")
        if self.phase in ("scrape", "extract"):
            self.tasks = OPS.copy()
        if self.phase == "seat_f2" and "BH_f2" not in self.last.receipts:
            self.tasks = OPS[4:]
        snap = {
            "seat_link": "link",
            "seat_f2": "BH_f2",
            "thumb": "BH_thumb",
            "f1": "BH_f1",
        }.get(self.phase)
        if snap and snap in self.last.receipts:
            self.history.append(self.tasks.pop(0))
            self.port.note(
                "boundary", history=self.history, receipts=self.last.receipts
            )
        if self.phase == "load":
            self.tasks = OPS[8:]
        n = self.held.get(i)
        if n and n != "palm":
            x = self.s.fk(self.last.q)[i][0][:2]
            self.mem[
                "module" if n == "print" and "link" in self.last.receipts else n
            ] = x.tolist()
        for k in [i, 1 - i]:
            if k != i and k not in self.held:
                continue
            self.held.pop(k, None)
            p, R = self.s.fk(self.last.q)[k]
            self.go(k, p, OPEN, r=logrot(R), watch=False)
            h = max(p[2] + 35, 995)
            side = 1 if self.retry % 2 else -1
            self.go(k, [*p[:2], min(h, 1040)], speed=88, watch=False)
            self.go(
                k,
                [p[0] - side * 24, p[1] + side * 18, min(h, 1040)],
                r=[0, -0.09, side * 0.21],
                watch=False,
            )
            self.port.note("alternate", hand=k, yaw=side * 0.21)

    def run(self, limit=None):
        self.last = self.port.observe()
        self.plan = self.port.decide()
        while True:
            try:
                self.go(1, [425, 192, 1005], other=[425, -290, 1005])
                break
            except Recover as exc:
                self.plan.clear()
                self.port.invalidate()
                self.port.note("recover", phase=self.phase, reason=str(exc))
                self.plan = self.port.decide()
        while self.tasks:
            if not self.plan:
                self.plan = self.port.decide()
            if not self.plan or self.plan[0] != self.tasks[0]:
                self.plan = []
                continue
            self.phase = self.plan.pop(0)
            self.executing = True
            self.port.note("skill", name=self.phase)
            try:
                getattr(self, self.phase)()
            except Recover as e:
                try:
                    self.recover(str(e))
                except Recover as fault:
                    self.port.note("retreat_failed", reason=str(fault))
                continue
            finally:
                self.executing = False
            self.history.append(self.tasks.pop(0))
            self.port.note(
                "boundary", history=self.history, receipts=self.last.receipts
            )
            if limit == self.phase:
                return "short"
        return "submitted"
