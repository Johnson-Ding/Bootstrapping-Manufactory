"""Scraper retention from camera, proprioception and masked pad samples only."""

import numpy as np
from goal_harness import norm, rotation

from handle import BASIS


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
        self.pitch = 0.0
        self.forward_steps = 0
        self.prev_flex = s.flex.copy()
        self.stable_since = None
        self.lag = self.flex_step = self.rise = 0.0
        self.previous_lag = 0.0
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
        self.flex_step = float(np.max(abs(s.flex - self.prev_flex)))
        self.prev_flex = s.flex.copy()
        self.previous_lag = self.lag
        self.rise = rise
        self.lag = 0.0 if rise is None else float(delta[2] - rise)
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
        # In RGB-only operation, both opposing finger groups must be
        # obstructed short of free closure while the palm sees the handle.
        obstructed = min(s.flex[:2]) < 0.10 and s.flex[2] < 0.10
        direct = p is not None and norm(p - s.xyz) < 17
        if (
            signal
            or not (paired or (not self.pressure and (obstructed or direct)))
            or self.flex_step > 0.035
        ):
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = o.ms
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

    def advance(self, o):
        # Tilt and feed are coupled: a lagging blade with changing fingers
        # suggests rotation inside the hand. Limit further horizontal load.
        hand = o.hands["right"]
        change = max(abs(hand.flex - self.reference))
        caution = (
            self.lag > 2
            or self.lag - self.previous_lag > 1.5
            or change > 0.04
            or self.flex_step > 0.02
        )
        feed = 0.0
        if self.forward_steps == 0 or (self.forward_steps < 2 and self.rise < 12 and change < 0.07):
            feed = 3.0 if caution else 4.0
            self.forward_steps += 1
        self.pitch = float(
            np.clip(self.pitch + (0.016 if feed else 0.043) + 0.003 * self.lag, 0, 0.18)
        )
        goal = hand.xyz + self.forward * feed
        goal[2] = min(self.anchor[2] + 55, hand.xyz[2] + (3 if feed else 24))
        rot = self.frame @ rotation([0, -self.pitch, 0]) @ BASIS.T
        return (
            ("unhook" if feed else "lift"),
            goal,
            rot,
            (20 if caution else 26) if feed else (42 if caution else 52),
        )
