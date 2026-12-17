"""Two measured wrists with a common torso. Robot kinematics only."""

import numpy as np

from whole import BodyIK, logrot, mj, norm


class PairedIK(BodyIK):
    def __init__(self, m, side, other):
        super().__init__(m, False, side)
        # Preserve the incoming passive target so reaction forces may be held.
        self.passive = other
        self.W = np.r_[self.weights, np.ones(7)]

    def solve(self, enc, control, p, R, edge, preview=False):
        d, m = self.d, self.m
        d.qpos[:33] = enc
        d.qpos[self.ids] = control[self.act]

        def wrist(site, goal, B):
            x, A = self.frame(site)
            e = np.r_[goal * 0.001 - x, 0.16 * logrot(B @ A.T)]
            mj.mj_jac(m, d, self.J[:3], self.J[3:], x, site.bodyid[0])
            J = self.J[:, self.ids].copy()
            J[3:] *= 0.16
            return e, J

        for i in range(100 if preview else 18):
            self.fk()
            a, A = wrist(self.right, p, R)
            b, B = wrist(self.left, *self.passive)
            cm = (d.subtree_com[self.base] - d.xpos[self.base])[:2]
            err = max(norm(a), norm(b))
            if err < 0.000018:
                break
            mj.mj_jacSubtreeCom(m, d, self.J[:3], self.base)
            J = np.vstack((A, B, self.J[:2, self.ids]))
            z = np.r_[a, b, np.clip(cm, [-0.131, -0.080], [0.131, 0.080]) - cm]
            q = d.qpos[self.ids]
            for _ in range(len(q)):
                W = J.T * self.W[:, None]
                dq = W @ np.linalg.solve(J @ W + 2e-5 * np.eye(len(z)), z)
                blocked = ((q <= self.lo + 0.001) & (dq < 0)) | (
                    (q >= self.hi - 0.001) & (dq > 0)
                )
                if not blocked.any():
                    break
                J[:, blocked] = 0.0
            d.qpos[self.ids] = np.clip(
                q + np.clip(dq, -0.06, 0.06), self.lo + 0.001, self.hi - 0.001
            )
        if (
            abs(cm[0]) >= 0.145
            or abs(cm[1]) >= 0.095
            or norm(p - self.passive[0]) < getattr(self, "clearance", 180)
        ):
            err = np.inf
        return d.qpos[self.ids].copy(), err
