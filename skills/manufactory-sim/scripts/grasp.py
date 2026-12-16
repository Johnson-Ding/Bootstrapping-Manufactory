"""Offline rigid-object grasp evaluator. Input rows are mm in the bench frame."""

import numpy as np


def stages(rows):
    keys = ["contact", "grip", "lift", "hold", "carry", "place"]
    out = dict.fromkeys(keys, None)
    base = None
    prev = pair = stable = release = 0
    drop = None
    floor = None
    for t, obj, hand, gap, contact, opposed, free, supported in rows:
        if base is None:
            base = obj.copy()
            floor = gap
        if contact and out["contact"] is None:
            out["contact"] = t
        if opposed:
            if not pair:
                ref = hand.copy()
                start = obj.copy()
            pair += 1
        else:
            pair = 0
        if pair >= 100 and out["grip"] is None:
            out["grip"] = t
        lifted = (
            pair >= 100
            and not supported
            and free
            and gap - floor >= 15
            and obj[2] - base[2] >= 15
            and hand[2] - ref[2] >= 15
            and np.linalg.norm(obj - start - (hand - ref)) <= 8
        )
        if lifted and out["lift"] is None:
            out["lift"] = t
        stable = stable + 1 if lifted else 0
        if stable >= 500 and out["hold"] is None:
            out["hold"] = t
        if (
            stable >= 500
            and np.linalg.norm((obj - start)[:2]) >= 30
            and out["carry"] is None
        ):
            out["carry"] = t
        if out["lift"] and not opposed and not supported and drop is None:
            drop = t
        if out["carry"] and not contact and supported and drop is None:
            if not release:
                placed = obj.copy()
            release = release + 1 if np.linalg.norm(obj - placed) < 2 else 0
            if release >= 300 and out["place"] is None:
                out["place"] = t
        else:
            release = 0
    return dict(**out, drop=drop)
