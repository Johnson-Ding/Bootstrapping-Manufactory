"""One bounded absolute intent per call. Only robot sensors cross the port."""

from dataclasses import dataclass

import numpy as np


def norm(x):
    return float(np.linalg.norm(x))


def rotation(v):
    t = norm(v)
    if t < 1e-12:
        return np.eye(3)
    a, b, c = np.array(v) / t
    K = np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * (K @ K)


def logrot(M):
    c = np.clip((np.trace(M) - 1) / 2, -1, 1)
    t = np.arccos(c)
    if t > np.pi - 0.00001:
        raise ValueError("replan rotation")
    return np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]]) * (
        0.5 if t < 1e-7 else t / (2 * np.sin(t))
    )


def cap(v, bound):
    return v * min(1.0, bound / max(norm(v), 1e-12))


@dataclass(frozen=True)
class Goal:
    side: str
    xyz: list
    rot: list
    grip: list
    timeout: int
    speed: float = 100.0
    angular: float = 0.75
    tolerance: float = 1.5
    force: float = 0.0
    keep: bool = False
    max_load: float = 5.0
    corridor: float = 32.0
    track: bool = False
    aux: dict = None

    def validate(self):
        if self.side not in ("right", "left"):
            raise ValueError("side")
        for v in (self.xyz, self.rot, self.grip):
            if np.shape(v) != (3,) or not np.isfinite(v).all():
                raise ValueError("target")
        if not (
            type(self.timeout) == int
            and 1 <= self.timeout <= 30000
            and 0 < self.speed <= 160
            and 0 < self.angular <= 1.2
            and 0.1 <= self.tolerance <= 5
            and 0.5 <= self.max_load <= 8
            and 0 <= self.force < self.max_load
            and 1 <= self.corridor <= 75
            and min(self.grip) >= -0.25
            and max(self.grip) <= 0.32
            and norm(self.rot) < np.pi
            and (not self.keep or self.force >= 0.2)
        ):
            raise ValueError("bounds")


@dataclass
class Sample:
    xyz: np.ndarray
    R: np.ndarray
    flex: np.ndarray
    load: np.ndarray
    blind: bool = False
    trip: str = ""
    target_ok: bool = True


class System0:
    """Measured pose servo with a rate-limited reference and bounded pressure trim."""

    def __init__(self, g, s):
        self.g = g
        self.p = s.xyz.copy()
        self.R = s.R.copy()
        self.f = s.flex.copy()
        self.trim = np.zeros(3)
        self.pair = None
        self.goal_R = rotation(g.rot)
        self.correction = 1.0

    def errors(self, s):
        return self.g.xyz - s.xyz, logrot(self.goal_R @ s.R.T), self.g.grip - s.flex

    def servo(self, s, residual):
        g = self.g
        # Recompute lookahead from measured error, never replay the last delta.
        ep, er, ef = self.errors(s)
        lead = min(19.0, g.speed * 0.15)
        aim = s.xyz + cap(ep * self.correction, lead)
        self.p += cap(aim - self.p, 0.01 * g.speed)
        target = rotation(cap(er, min(0.14, g.angular * 0.16))) @ s.R
        self.R = rotation(cap(logrot(target @ self.R.T), 0.01 * g.angular)) @ self.R
        raw = np.asarray(g.grip).copy()
        if g.force:
            if self.pair is None and max(s.load[:2]) > 0.12:
                self.pair = int(np.argmax(s.load[:2]))
            # Once loaded, regulate each contacted pad instead of closing through it.
            hot = s.load > 0.12
            inc = np.clip(
                0.002 * (g.force - s.load) + np.clip(residual, -0.0025, 0.0025),
                -0.01,
                0.0024,
            )
            inc[s.load > 4] = np.minimum(inc[s.load > 4], -0.006)
            raw[hot] = np.minimum(raw[hot], self.f[hot] + inc[hot])
            if g.keep:
                raw = np.minimum(raw, self.f + 0.001)
        self.f += np.clip(raw - self.f, -0.006, 0.006)
        self.f = np.clip(self.f, -0.25, 0.32)
        return self.p.copy(), self.R.copy(), self.f.copy()


class TransferAdapter:
    """Mixin for simulated plants exposing inverse, rec and steps."""

    def reachable(self, side, xyz, rot):
        q, error = self.inverse(side, xyz, rot)
        ok = bool(np.isfinite(q).all() and np.isfinite(error) and error <= 0.00045)
        self.rec.note(
            self.steps, "ik", ok=ok, error_mm=float(error * 1000) if np.isfinite(error) else None
        )
        return ok

    def limit_transfer(self, cmd, prev, closing):
        """Call every tick after finger trim, before final actuator limits."""
        if not getattr(self, "transport", False):
            self.transfer_origin = None
        elif closing:
            if getattr(self, "transfer_origin", None) is None:
                self.transfer_origin = prev.copy()
            return np.clip(cmd, self.transfer_origin - 0.008, self.transfer_origin + 0.008)
        return cmd
