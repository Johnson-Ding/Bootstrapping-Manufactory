"""Camera geometry and completed views. Angles are radians, positions are mm."""

import numpy as np
from goal_harness import logrot

# Head yaw about +Z, then pitch down about the local +Y axis, both 1:1.
# Keep angular margins inside the robot's actual joint and actuator ranges.
LIMITS = ((-0.523, 0.523), (-0.35, 1.57))
VIEWS = ((-0.45, 0.92), (0.0, 0.87), (0.5, 1.12), (0.5, 0.65), (-0.5, 1.25), (0.0, 1.35))
VISIBLE = ((-0.45, 0.92), (-0.30, 0.98), (-0.45, 1.10), (-0.18, 1.04), (-0.5, 0.78), (0.0, 0.96))
REVIEW = ((-0.34, 0.91), (-0.50, 0.98), (-0.28, 1.02))


def calibration(rotation):
    # MuJoCo camera columns are right, up, backward. The lens center
    # is 90 mm forward and 55 mm up from the two coincident head axes.
    r = rotation.reshape(3, 3)
    yaw = np.arctan2(r[0, 0], -r[1, 0])
    pitch = np.arctan2(r[2, 2], r[2, 1])
    return (float(yaw), float(pitch)), 55 * r[:, 1] - 90 * r[:, 2]


def recovery_views(hint, view):
    # Aim from the head pivot, not the world origin or the displaced lens.
    pivot = view.origin - view.offset
    dx, dy, _ = hint - pivot
    bearing = float(np.clip(np.arctan2(dy, dx), -0.50, 0.50))
    inward = 1 if bearing <= 0 else -1
    # At a mechanical stop, fan back into the reachable sector. Clamping
    # each former offset separately could issue the same view repeatedly.
    return tuple(
        (bearing + inward * d, pitch)
        for d, pitch in (
            (0, 0.92),
            (0.16, 0.99),
            (0.02, 1.10),
            (0.30, 0.86),
            (0.14, 0.79),
            (0.32, 1.14),
        )
    )


def distinct(a, b):
    return np.hypot(a[0] - b[0], a[1] - b[1]) >= 0.075


class Views:
    def __init__(self):
        self.seen = []
        self.cursor = 0
        self.failed_wrist = []
        self.origin = None
        self.withdrawn = False
        self.pending = None

    def alternate(self, s, held):
        # Move toward the right shoulder, keeping wrist orientation. After
        # clearance, keep the achieved wrist still and change only the head.
        # A held object must never be dragged sideways to obtain a view.
        still = (0, 0, 0)
        offsets = [still] if held else [(-20, -45, 0), still, (-35, 0, 5)]
        if self.withdrawn:
            offsets = [still] + [v for v in offsets if v != still]
        if self.origin is None:
            self.origin = s.xyz.copy(), logrot(s.R)
        for delta in offsets:
            origin, rot = (s.xyz, logrot(s.R)) if delta == still else self.origin
            x = origin + delta
            if not any(
                np.allclose([*x, *rot], old, rtol=0, atol=1e-5) for old in self.failed_wrist
            ):
                return x, rot
        return None

    def select(self, o, options):
        current = o.search.head if o.search else None
        # A changed visibility cue can change the candidate family mid-scan.
        # Search the regular grid as well if the two families overlap.
        for grid in (options, VIEWS, VISIBLE):
            for k in range(len(grid)):
                i = (self.cursor + k) % len(grid)
                head = grid[i]
                if current is not None and not distinct(head, current):
                    continue
                if not all(distinct(head, v) for v in self.seen):
                    continue
                self.cursor = (i + 1) % len(grid)
                self.pending = (o.ms, head)
                return i, head
        raise RuntimeError("no distinct head candidate")

    def finish(self, o, last):
        if self.pending is None:
            return
        start, goal = self.pending
        self.pending = None
        if last != "achieved":
            return
        measured = goal
        if o.search is not None:
            measured = o.search.head
            if (
                measured is None
                or o.ms <= start
                or not np.allclose(measured, goal, atol=0.035, rtol=0)
            ):
                return
        if all(distinct(measured, v) for v in self.seen):
            self.seen.append(measured)
