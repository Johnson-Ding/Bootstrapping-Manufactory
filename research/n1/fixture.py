"""Idealized observations for testing decisions, never commands or task receipts."""

import numpy as np

from .servo import Sample, rotation
from .perception import Observation


class Bench:
    def __init__(self, plant):
        self.plant = plant
        self.ms = 0
        self.hands = {k: plant.read(k) for k in ("left", "right")}
        parts = dict(
            scraper=[450, -200, 820],
            link=[770, 0, 880],
            base=[540, 0, 790],
            motor=[330, 230, 800],
            pin=[400, 240, 810],
            pad=[460, 250, 815],
            f1=[540, 320, 795],
            f2=[520, 180, 795],
            thumb=[560, -270, 800],
            driver=[350, -390, 860],
            weight=[600, -200, 790],
        )
        parts.update({f"screw{i}": [330 + 34 * i, 400, 800] for i in range(6)})
        self.points = {k: np.array(v, float) for k, v in parts.items()}
        self.mounted = set()
        self.carried = None
        self.palms = {"right": {}, "left": {}}

    def snapshot(self, hidden=()):
        points = {k: v.copy() for k, v in self.points.items() if k not in hidden}
        loads = self.plant.channels()
        hands = {}
        for side, load in zip(("right", "left"), loads.reshape(2, 3)):
            s = self.hands[side]
            hands[side] = Sample(s.xyz.copy(), s.R.copy(), s.flex.copy(), load.copy())
        return Observation(
            self.ms, hands, points, {s: p.copy() for s, p in self.palms.items()}
        )

    def nearest(self, xyz, prefix="", exclude=()):
        return min(
            (k for k in self.points if k.startswith(prefix) and k not in exclude),
            key=lambda k: np.linalg.norm(self.points[k] - xyz),
        )

    def respond(self, action, drop=False):
        # Follow the actual requested pose. Simulate a visible part in the closing hand.
        g, phase = action.goal, action.phase
        self.ms += action.dwell + 100
        xyz = np.asarray(g.xyz)
        self.hands[g.side] = Sample(xyz, rotation(g.rot), np.array(g.grip), np.zeros(3))
        if phase == "close":
            self.carried = self.nearest(xyz, exclude=self.mounted)
        if phase == "inspect_place" and self.carried:
            self.mounted.add(self.carried)
        if drop or (g.side == "right" and max(g.grip) <= 0):
            self.carried = None
        if self.carried and g.side == "right":
            if self.carried == "f2":
                for part in ("motor", "link", "pin", "pad"):
                    self.points[part] += xyz - self.points["f2"]
            self.points[self.carried] = xyz.copy()
        self.palms[g.side] = {}
        if self.carried:
            name = "screw" if self.carried.startswith("screw") else self.carried
            self.palms["right"] = {name: 120}
        if phase in ("brace", "touch"):
            self.palms[g.side] = {
                k: 120 for k, v in self.points.items() if np.linalg.norm(xyz - v) < 26
            }
        if phase == "draw":
            self.points["link"] -= [85, 0, 0]
        elif phase in ("bend", "straighten"):
            self.points["pad"] += [0, 10 if phase == "bend" else -10, 0]
        elif phase == "drive":
            self.points[self.nearest(xyz, "screw")] -= [0, 0, 2]
        elif phase == "release":
            self.points["weight"][2] = 790
        raw = self.plant.d.sensordata
        raw[:] = 0.0
        if self.carried:
            raw[:3] = [2.0, 1.0, 3.0]
        return self.snapshot()
