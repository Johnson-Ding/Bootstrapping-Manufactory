"""Constrained task-space IK from robot encoders and nominal robot kinematics."""

import mujoco as mj
import numpy as np

from goal_harness import cap, logrot, norm


class BodyIK:
    def __init__(self, m, fixed, side="right"):
        self.m = m
        self.d = mj.MjData(m)
        self.base = m.body("base").id
        self.fixed = fixed
        self.side = side
        passive = "left" if side == "right" else "right"
        names = (
            [f"torso_{i}" for i in range(6)]
            + [f"{side}_arm_{i}" for i in range(7)]
            + [f"{passive}_arm_{i}" for i in range(7)]
        )
        self.ids = np.array([m.joint(n).id for n in names])
        self.act = np.array(
            [int(np.flatnonzero(m.actuator_trnid[:, 0] == j)[0]) for j in self.ids]
        )
        assert np.array_equal(m.jnt_dofadr[self.ids], self.ids) and np.array_equal(
            m.jnt_qposadr[self.ids], self.ids
        )
        assert np.all(m.actuator_gear[self.act, 0] == 1)
        self.lo = np.maximum(
            m.jnt_range[self.ids, 0], m.actuator_ctrlrange[self.act, 0]
        )
        self.hi = np.minimum(
            m.jnt_range[self.ids, 1], m.actuator_ctrlrange[self.act, 1]
        )
        if side == "left":
            self.hi[1] = min(self.hi[1], 0.655)
        self.J = np.empty((6, m.nv))
        self.right = m.site(side + "_tcp")
        self.left = m.site(passive + "_tcp")
        self.free = np.arange(6 if fixed else 0, 13)
        self.weights = np.array(
            [0.02, 0.065, 0.075, 0.085, 0.05, 0.18, 1, 1, 1, 1, 1, 1, 1]
        )[self.free]
        if side == "left":
            self.weights = np.array(
                [0.06, 0.05, 0.2, 0.15, 0.1, 0.3, 1, 1, 1, 1, 1, 1, 1]
            )[self.free]
        self.left_goal = None

    def fk(self):
        mj.mj_kinematics(self.m, self.d)
        mj.mj_comPos(self.m, self.d)

    def frame(self, site):
        k = site.bodyid[0]
        R = self.d.xmat[k].reshape(3, 3)
        return self.d.xpos[k] + R @ site.pos, R

    def solve(self, enc, control, p, R, edge, preview=False):
        self.failure = None
        m, d = self.m, self.d
        d.qpos[:33] = enc
        origin = control[self.act]
        d.qpos[self.ids] = origin
        self.fk()
        a = self.free
        j = self.ids[a]
        # Permit smooth withdrawal from an inherited stop, never command
        # outside it. Increase reserve as the shoulder and elbow move inward.
        reserve = 0.025 if preview else 0.0008
        lo = np.minimum(self.lo + 0.032, np.maximum(self.lo, origin + reserve))
        hi = np.maximum(self.hi - 0.032, np.minimum(self.hi, origin - reserve))
        offset = edge * 0.001
        target = p * 0.001 + R @ offset
        # Reference changes with forward extension and lateral bearing.
        bias = np.zeros(13)
        reach = np.clip((p[0] - 430) / 210, 0, 1)
        yaw = np.arctan2(p[1] + 180, p[0])
        bias[:6] = m.key("home").qpos[3:9] + [
            0,
            0.07 * reach,
            0.03 * reach,
            -0.024 * reach,
            0,
            0.42 * yaw,
        ]
        if self.side == "left":
            bias[:6] = m.key("home").qpos[3:9] + [
                0,
                0.13 * reach,
                0.1 * reach,
                0.04 * reach,
                0,
                -0.12 * reach,
            ]
        bias[6:] = np.clip(origin[6:13], self.lo[6:13] + 0.20, self.hi[6:13] - 0.20)
        null = cap(
            (bias[a] - origin[a]) * (0.38 if preview else 0.025),
            0.075 if preview else 0.003,
        )
        err = np.inf
        for i in range(65 if preview else 10):
            x, B = self.frame(self.right)
            at = x + B @ offset
            try:
                e = np.r_[target - at, 0.18 * logrot(R @ B.T)]
            except ValueError:
                self.failure = dict(reason="rotation singularity")
                return origin, np.inf
            err = norm(e)
            balance = getattr(self, "balance", False)
            com = d.subtree_com[self.base] - d.xpos[self.base]
            need = np.clip(com[:2], [-0.126, -0.077], [0.126, 0.077]) - com[:2]
            if i and err < 0.000025 and (not balance or norm(need) < 0.001):
                break
            mj.mj_jac(m, d, self.J[:3], self.J[3:], at, self.right.bodyid[0])
            A = self.J[:, j].copy()
            A[3:] *= 0.18
            if balance and norm(need) > 1e-5:
                mj.mj_jacSubtreeCom(m, d, self.J[:3], self.base)
                idx = np.flatnonzero(abs(need) > 1e-6)
                A = np.vstack([A, self.J[:3][:, j][idx]])
                e = np.r_[e, need[idx]]
            z = null.copy() if not i else np.zeros(len(j))
            if self.side == "left" and not i:
                elbow = m.body("link_left_arm_3").id
                mj.mj_jacBody(m, d, self.J[:3], None, elbow)
                lateral = self.J[1, j]
                # Fold inward in the blade/hand task null space before
                # crossing the open door plane with the elbow.
                penalty = (
                    np.clip((d.xpos[elbow, 1] - 0.175) * 9, 0, 1) if p[1] < 265 else 0
                )
                z -= penalty * cap(
                    lateral * (0.15 if preview else 0.025), 0.045 if preview else 0.009
                )
            q = d.qpos[j]
            for _ in range(len(j)):
                W = A.T * self.weights[:, None]
                dq = z + W @ np.linalg.solve(A @ W + 2e-5 * np.eye(len(e)), e - A @ z)
                blocked = ((q <= lo[a] + 1e-7) & (dq < 0)) | (
                    (q >= hi[a] - 1e-7) & (dq > 0)
                )
                if not blocked.any():
                    break
                A[:, blocked] = 0
                z[blocked] = 0
            d.qpos[j] = np.clip(q + np.clip(dq, -0.08, 0.08), lo[a], hi[a])
            self.fk()
        # Clear the passive palm away from the active corridor. The left
        # wrist gets its own Jacobian after each torso update.
        x, _ = self.frame(self.left)
        if self.left_goal is None and not preview:
            self.left_goal = x + (
                [-0.245, -0.057, 0.20]
                if self.side == "right"
                else [-0.045, -0.12, 0.04]
            )
        # Turn the loose palm inward before folding the elbow. Move back
        # out to receiving space only once clear of the door.
        guide = None if preview else self.left_goal.copy()
        if (
            not preview
            and self.side == "right"
            and not getattr(self, "stationary", False)
        ):
            guide[1] -= 0.105 * np.clip((x[0] - 0.435) / 0.075, 0, 1)
        left = self.ids[13:]
        mj.mj_jac(m, d, self.J[:3], None, x, self.left.bodyid[0])
        A = self.J[:3, left]
        dq = A.T @ np.linalg.solve(
            A @ A.T + 0.0002 * np.eye(3),
            cap(guide - x, 0.0025) if not preview else np.zeros(3),
        )
        d.qpos[left] = np.clip(origin[13:] + dq, lo[13:], hi[13:])
        self.fk()
        x, B = self.frame(self.right)
        err = max(
            norm(np.r_[p * 0.001 - x, 0.18 * logrot(R @ B.T)]),
            norm(target - x - B @ offset),
        )
        com = d.subtree_com[self.base] - d.xpos[self.base]
        # Inner rectangle of wheel/caster footprint. Keep a tipping
        # reserve for unmodelled load and use bounded joint slew.
        stable = abs(com[0]) < 0.145 and abs(com[1]) < 0.095
        leftpos, _ = self.frame(self.left)
        clear = norm(leftpos - x) > 0.18 and leftpos[0] < 0.69
        out = d.qpos[self.ids].copy()
        if not (
            stable
            and (preview or clear)
            and np.isfinite(out).all()
            and np.all((out >= self.lo) & (out <= self.hi))
        ):
            self.failure = dict(
                reason="support reserve"
                if not stable
                else "passive wrist clearance"
                if not (preview or clear)
                else "joint bounds",
                com_mm=(com[:2] * 1000).round(2).tolist(),
                support_mm=[145, 95],
            )
            err = np.inf
        elif err > 0.00045:
            self.failure = dict(
                reason="pose residual exceeds IK tolerance",
                residual_mm=float(err * 1000),
                limit_mm=0.45,
            )
        return out, err
