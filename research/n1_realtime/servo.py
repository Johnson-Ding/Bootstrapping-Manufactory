import numpy as np

from dual import PairedIK
from goal_harness import cap, logrot, rotation
from limits import CONTACT, RELIEVE

SIDES = ["right", "left"]


class Servo:
    def __init__(self, m):
        self.ik = PairedIK(m, "right", None)
        self.ik.clearance = 145
        self.target = {}
        self.grip = np.full((2, 3), -0.19)
        self.prod = np.zeros(4)
        self.u = m.key_ctrl[0].copy()
        self.err = 0

    def fk(self, q):
        k = self.ik
        k.d.qpos[:33] = q
        k.fk()
        return [(p * 1000, R.copy()) for p, R in map(k.frame, [k.right, k.left])]

    def tick(self, q, touch, speed, residual=0):
        k = self.ik
        u = self.u
        real = self.fk(q)
        ref = q.copy()
        ref[k.ids] = u[k.act]
        goal = []
        for i, (p, R) in enumerate(self.fk(ref)):
            x, A = self.target.get(i, (p, R))
            y, B = real[i]
            z = y + cap(x - y, max(4, 0.17 * speed))
            goal.append(
                (
                    p + cap(z - p, speed * 0.01),
                    rotation(cap(logrot(A @ R.T), 0.012)) @ R,
                )
            )
        k.passive = goal[1]
        a, e = k.solve(q, u, *goal[0], 0)
        self.err = e
        u[k.act] += np.clip(a - u[k.act], -0.018, 0.018)
        for i, s in enumerate([25, 29]):
            adjust = np.clip((touch[i] - RELIEVE) * 0.003, 0, 0.04)
            u[s : s + 3] += np.clip(
                self.grip[i]
                + np.where(touch[i] > CONTACT, residual, 0)
                - adjust
                - u[s : s + 3],
                -0.012,
                0.012,
            )
        u[32:] += np.clip(self.prod - u[32:], -0.01, 0.01)
        return u.copy()
