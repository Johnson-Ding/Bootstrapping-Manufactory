"""Plant boundary. Evaluate the same contact rules online and in a fresh replay."""

from collections import defaultdict, deque

import mujoco as mj
import numpy as np

from goal_harness import norm

P = "BH_palm"
L = "printed_link"
F = "BH_f2"
MATES = {
    "link": ("product_f2", L, [0, 0, 0]),
    "BH_f2": (P, F, [28, 36, 0]),
    "BH_f1": (P, "BH_f1", [-28, 36, 0]),
    "BH_thumb": ("product_rotor", "BH_thumb", [0, -36, 0]),
}
SIDES = ("right", "left")


def angle(R):
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) * 0.5, -1, 1)))


def opposed(f, s, n):
    return [f[s + "_thumb", n], f[s + "_f1", n] + f[s + "_f2", n]]


def qualify(a):
    if len(a) < 40:
        return False
    tail = list(a)[-40:]
    x, R = tail[-1][:2]
    return all(
        norm(p) <= 2
        and angle(A) <= 3
        and norm(x - p) < 0.5
        and angle(A.T @ R) < 1
        and force > 0.03
        for p, A, force in tail
    )


class Pair:
    def __init__(self):
        self.rows = deque(maxlen=3000)

    def sample(self, t, support, held, x, R, p, B, loads):
        a = self.rows
        if min(loads) <= 0.12 or (a and t != a[-1][0] + 1):
            a.clear()
            if min(loads) <= 0.12:
                return
        a.append((t, p.copy(), B.copy(), x.copy(), loads))
        if len(a) < 250 or norm(x) > 2 or angle(R) > 3:
            return
        for j in range(len(a) - 250, -1, -1):
            t0, _, _, z, _ = a[j]
            if z[2] - x[2] >= 8 and norm(z[:2]) <= 6:
                break
        else:
            return
        w = list(a)[j:]
        drift = max(norm(r[1] - p) for r in w)
        turn = max(angle(r[2].T @ B) for r in w)
        if drift > 3 or turn > 3:
            return
        return dict(
            start=t0,
            end=t,
            ms=t - t0 + 1,
            support=support,
            moving=held,
            stroke_mm=z[2] - x[2],
            start_mm=z.tolist(),
            end_mm=x.tolist(),
            error_deg=angle(R),
            drift_mm=drift,
            drift_deg=turn,
            min_N=np.min([r[4] for r in w], axis=0).tolist(),
        )


class Mechanism:
    def __init__(self, m, audit=False):
        self.audit = audit
        self.check = mj.MjData(m)
        self.m = m
        self.names = [
            "sense_pad"
            if m.body(i).name == "sense_pad"
            else m.body(m.body_weldid[i]).name
            for i in m.geom_bodyid
        ]
        self.blade = m.geom("blade").id
        self.handle = m.geom("grip").id
        self.buf = np.empty(6)
        self.lock = {}
        self.both = {}
        self.fit = {n: deque(maxlen=40) for n in MATES}
        self.pair = {(n, s): Pair() for n in MATES for s in SIDES}
        self.events = []
        self.axes = {
            n: (m.body(a).id, m.body(b).id, np.array(p))
            for n, (a, b, p) in MATES.items()
        }

    def forces(self, d):
        f = defaultdict(float)
        c = d.contact
        for i, (u, v) in enumerate(c.geom):
            a, b = self.names[u], self.names[v]
            mj.mj_contactForce(self.m, d, i, self.buf)
            force = max(0.0, self.buf[0])
            f[a, b] += force
            f[b, a] += force
            if u == self.handle or v == self.handle:
                f[b if u == self.handle else a, "handle"] += force
            if u == self.blade or v == self.blade:
                f["blade", b if u == self.blade else a] += force
            if a == "world" or b == "world":
                f[
                    self.m.geom(u if a == "world" else v).name, b if a == "world" else a
                ] += force
        return f

    def pose(self, d, n):
        a, b, p = self.axes[n]
        R = d.xmat[a].reshape(3, 3)
        return R.T @ (d.xpos[b] - d.xpos[a]) * 1000 - p, R.T @ d.xmat[b].reshape(3, 3)

    def tick(self, d, t, f=None):
        for n, (a, b, off) in self.axes.items():
            if n in self.lock or (n != "link" and "link" not in self.lock):
                continue
            x, R = self.pose(d, n)
            if norm(x) > 70:
                self.fit[n].clear()
                continue
            if f is None:
                f = self.forces(d)
            u, v, _ = MATES[n]
            support = F if n == "link" else P
            moving = L if n == "BH_f2" else v
            joint = f[u, v]
            self.fit[n].append((x, R, joint))
            proof = None
            for h, s in enumerate(SIDES if self.audit else ()):
                other = SIDES[1 - h]
                loads = opposed(f, s, support) + opposed(f, other, moving)
                k = d.body(support)
                row = self.pair[n, s].sample(
                    t,
                    [s, support],
                    [other, moving],
                    x,
                    R,
                    1000 * k.xpos,
                    k.xmat.reshape(3, 3),
                    loads,
                )
                if row:
                    proof = row
            if joint <= 0.03 or not qualify(self.fit[n]):
                continue
            # Contact solver fields describe the start of the most recent step.
            # Capture the actual pose at activation without disturbing the live cache.
            self.check.qpos[:] = d.qpos
            mj.mj_kinematics(self.m, self.check)
            x, R = self.pose(self.check, n)
            if norm(x) > 2 or angle(R) > 3:
                continue
            eq = self.m.equality("fasten_" + n)
            assert not d.eq_active[eq.id]
            eq.data[3:6] = (x + off) * 0.001
            mj.mju_mat2Quat(eq.data[6:10], R.ravel())
            d.eq_active[eq.id] = 1
            self.lock[n] = t
            if proof:
                self.both[n] = proof
            self.events.append(
                dict(
                    t=t,
                    snap=n,
                    mm=x.tolist(),
                    deg=angle(R),
                    min_contact_N=min(r[2] for r in self.fit[n]),
                    paired=proof,
                )
            )
