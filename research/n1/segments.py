import numpy as np

class Segments:
    """Independent contact-to-release records. No sticky first-drop flag."""

    def __init__(self):
        self.rows = []
        self.current = None
        self.pair = 0

    def add(self, t, obj, hand, low, contact, opposed, free, supported):
        if contact and (self.current is None or self.current["released"] is not None and opposed):
            self.current = {
                "start": t,
                "contact": t,
                "grip": None,
                "lift": None,
                "hold": None,
                "carry": None,
                "released": None,
                "drop": None,
                "place": None,
            }
            self.rows.append(self.current)
            self.pair = self.stable = self.rest = 0
        a = self.current
        if a is None:
            return
        a["end"] = t
        if opposed:
            if not self.pair:
                self.ref = hand.copy()
                self.base = obj.copy()
                self.low = low
            self.pair += 1
            if self.pair == 100:
                a["grip"] = t
            lifted = (
                self.pair >= 100
                and free
                and low - self.low >= 15
                and obj[2] - self.base[2] >= 15
                and hand[2] - self.ref[2] >= 15
                and np.linalg.norm(obj - self.base - (hand - self.ref)) <= 8
            )
            self.stable = self.stable + 1 if lifted else 0
            if lifted and a["lift"] is None:
                a["lift"] = t
            if self.stable >= 500:
                a["hold"] = a["hold"] or t
                if np.linalg.norm((obj - self.base)[:2]) >= 30:
                    a["carry"] = a["carry"] or t
            return
        if self.pair:
            a["released"] = t
            if a["lift"] and not supported:
                a["drop"] = t
            self.pair = 0
        if a["carry"] and not contact and supported and a["drop"] is None:
            if self.rest == 0:
                self.placed = obj.copy()
            self.rest = self.rest + 1 if np.linalg.norm(self.placed - obj) < 2 else 0
            if self.rest >= 300:
                a["place"] = t
                self.current = None
        else:
            self.rest = 0
            if not contact and (not a["carry"] or a["drop"]):
                self.current = None
