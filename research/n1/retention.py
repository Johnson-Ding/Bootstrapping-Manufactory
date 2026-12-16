"""Scraper retention from camera, proprioception and masked pad samples only."""

import numpy as np
from .servo import norm, rotation

from .handle import BASIS


def opposition(s):
    return min(max(s.load[:2]), s.load[2]) > 0.12


class Retention:
    def __init__(self, o, pick, axes):
        s = o.hands["right"]
        self.anchor = s.xyz.copy()
        self.pick = pick.copy()
        self.frame = axes.T @ BASIS
        self.forward = self.frame[:, 0].copy()
        self.forward[2] = 0
        self.forward /= max(norm(self.forward), 1e-6)
        self.raised = rotation([0, -0.045, 0])
        self.lift_rot = self.frame @ self.raised @ BASIS.T
        self.reference = s.flex.copy()
        self.pressure = opposition(s)
        self.area = o.palms["right"].get("scraper", 0)
        self.hint = pick.copy()
        self.base = self.edge(o)
        self.last = -1
        self.signal = None
        self.count = self.good = 0
        self.clear_since = None
        self.verified = False

    def edge(self, o):
        """Lower visible blue blade surface in a design-relative search volume."""
        if o.search is None:
            # A directly tracked 3D tool is also usable with uncalibrated RGB.
            p = o.points.get("scraper")
            return p[2] if p is not None else None
        points = o.search.blade
        if points is None or len(points) < 12:
            return None
        # 280 mm to the tip, 96 x 51 mm blade. The grip can rise
        # independently of the tip, so leave room below the expected pose.
        local = (points - self.pick - (o.hands["right"].xyz - self.anchor)) @ self.frame
        mask = np.all(abs(local - [232, 0, -67]) < [62, 54, 86], axis=1)
        if mask.sum() < 12:
            return None
        dx, dy, dz = np.ptp(local[mask], axis=0)
        if not (40 <= dx <= 111 and 14 <= dy <= 66 and dz <= 32):
            return None
        return float(np.percentile(points[mask, 2], 10))

    def sample(self, o):
        if o.ms <= self.last:
            return self.signal
        self.last = o.ms
        s = o.hands["right"]
        palm = o.palms["right"].get("scraper", 0)
        visible = palm >= 90
        paired = opposition(s)
        pressure_lost = self.pressure and not paired
        self.pressure |= paired
        delta = s.xyz - self.anchor
        p = o.points.get("scraper")
        apart = p is not None and norm(s.xyz - p) > 20 and norm(p - self.pick) < 18
        empty = not visible and not paired and (apart or pressure_lost or min(s.flex) > 0.10)
        change = np.max(abs(s.flex - self.reference))
        edge = self.edge(o)
        rise = None if self.base is None or edge is None else edge - self.base
        # Detect a pivot against the rest while the wrist is still ascending.
        lag = not self.verified and rise is not None and delta[2] - rise > 9
        slip = lag or (visible and (change > 0.095 or (palm < 0.80 * self.area and change > 0.052)))
        if visible and not apart:
            self.hint = self.pick + delta
        signal = None
        if empty:
            signal = "lost_pressure" if self.pressure else "lost_visual"
        elif slip:
            signal = "sliding"
        elif pressure_lost:
            signal = "pressure_gap"
        elif not visible or np.mean(s.flex) < -0.08:
            signal = "obscured"
        elif not self.verified and rise is None:
            signal = "edge_hidden"
        # Clearance needs co-motion and a stable handle, not just high TCP.
        # Conservative optical margin above a 15 mm rise. Never awards credit.
        clear = (
            signal is None
            and rise is not None
            and rise >= 24
            and delta[2] >= 35
            and -22 <= delta[2] - rise <= 8
            and palm >= 0.80 * self.area
        )
        if not clear:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = o.ms
        self.count = self.count + 1 if signal == self.signal else 1
        self.good = self.good + 1 if signal is None else 0
        self.signal = signal
        return signal

    def clear(self, ms):
        return self.clear_since is not None and ms - self.clear_since >= 500
