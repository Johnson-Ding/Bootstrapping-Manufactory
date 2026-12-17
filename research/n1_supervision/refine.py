"""Local sensor feedback. All coordinates are robot measurements, mm and radians."""

from dataclasses import dataclass

import numpy as np

from goal_harness import cap


@dataclass(frozen=True)
class Limits:
    factor: int = 3

    def __post_init__(self):
        if self.factor not in (1, 3):
            raise ValueError("threshold factor")

    @property
    def contact(self):
        return round(0.10 * self.factor, 2)

    @property
    def opposed(self):
        return round(0.12 * self.factor, 2)

    @property
    def relieve(self):
        return 4.0 * self.factor

    @property
    def stop(self):
        return 5.0 * self.factor


PRECISION = {"insert", "probe", "drive", "blade"}


def pair(f):
    return min(sum(f[:2]), f[2])


class Guard:
    def __init__(self, limits=Limits()):
        self.limits = limits
        self.weak = self.zero = self.high = 0
        self.peak = 0.0

    def tick(self, load, held):
        self.high = self.high + 1 if max(load) > self.limits.relieve else 0
        if max(load) >= self.limits.stop or self.high >= 10:
            return "overload"
        if not held:
            self.weak = self.zero = self.peak = 0
            return
        strength = pair(load)
        self.peak = max(strength, 0.998 * self.peak)
        self.zero = self.zero + 1 if max(load) < 0.035 else 0
        self.weak = self.weak + 1 if strength < max(0.06, 0.26 * self.peak) else 0
        if self.zero >= 18:
            return "lost"
        if self.weak >= 40:
            return "slip"


class Refine:
    """No integral windup. Separate unilateral contact from opposed preload."""

    def __init__(self, enabled):
        self.enabled = enabled
        self.bias = np.zeros(3)
        self.trim = np.zeros(3)
        self.prev = None
        self.backoffs = 0
        self.retry = 0
        self.bad = 0

    def update(self, op, h, cmd, residual, direction, lag, visible, baseline):
        if not self.enabled:
            return None
        f = h.load
        if self.prev is None:
            self.prev = f.copy()
        rate = f - self.prev
        self.prev = f.copy()
        delta = f - baseline
        # Only infer a lateral direction from the opposed fingers' layout.
        asym = sum(f[:2]) - f[2]
        axis = h.R[:, 1]
        contact = max(f) > 0.09
        if (
            op in ("grip", "support", "carry", "blade", "insert", "drive", "probe")
            and contact
        ):
            # Low preload while establishing contact. Joint deflection caps
            # all positive moves, including learned residuals.
            setpoint = (
                np.array([0.55, 0.55, 1.10])
                if op != "support"
                else np.array([0.3, 0.3, 0.5])
            )
            trim = (
                0.0016 * (setpoint - f)
                - 0.001 * rate
                + np.clip(residual, -0.00045, 0.00045)
            )
            trim = np.minimum(trim, 0.045 - (cmd - h.flex))
            self.trim = np.clip(
                self.trim + np.where(f > 0.06, np.clip(trim, -0.004, 0.0016), 0),
                -0.028,
                0.018,
            )
            if op == "grip" and pair(f) < 0.12:
                self.bias = cap(
                    self.bias - axis * np.clip(asym * 0.17, -0.22, 0.22), 2.0
                )
                self.trim[f > 0.12] = np.minimum(0, self.trim[f > 0.12])
        if op in PRECISION:
            # Incremental pressure relative to the grasp, never absolute force
            # as a proxy for axial seating. Check the encoder lag independently.
            skew = sum(delta[:2]) - delta[2]
            jam = lag > 5.2 or max(delta) > 0.65 or abs(skew) > 0.48
            self.bad = self.bad + 1 if jam else 0
            if self.retry:
                self.retry -= 1
                return "unload"
            if self.bad >= 2:
                self.bad = 0
                self.backoffs += 1
                self.trim = np.minimum(self.trim, 0)
                if self.backoffs > 2 or not visible or op == "drive":
                    return "inspect"
                self.retry = 6
                self.bias = cap(self.bias - axis * np.clip(skew, -0.55, 0.55), 1.1)
                return "unload"
        return None
