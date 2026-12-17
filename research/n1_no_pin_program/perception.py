"""Calibrated head RGB-D and two RGB palms. All coordinates below are mm."""

from dataclasses import dataclass,replace

import numpy as np
from sense25 import cloud

from handle import View, view


@dataclass(frozen=True)
class Observation:
    ms: int
    hands: dict
    points: dict
    palms: dict
    digest: str = ""
    search: View | None = None
    head_digest: str = ""

    def summary(self):
        return {
            "points": self.points,
            "palms": self.palms,
            "digest": self.digest,
            "head_digest": self.head_digest,
            "search": self.search.summary() if self.search else None,
            "hands": {
                k: {"xyz": v.xyz, "flex": v.flex, "R": v.R, "load": v.load}
                for k, v in self.hands.items()
            },
        }


def colors(im):
    r, g, b = im.astype(np.float32).transpose(2, 0, 1)
    return {
        "orange": (r > 200) & (g > 115) & (g < 212) & (b < 78),
        "shoe": (r > 140) & (g > 0.35 * r) & (g < 0.72 * r) & (b > 0.135 * r) & (b < 0.38 * r),
        "mint": (g > 105) & (r < 0.62 * g) & (r > 0.29 * g) & (b > 0.68 * g) & (b < 0.98 * g),
        "teal": (g > 75) & (r < 0.34 * g) & (b > 0.8 * g) & (b < 1.04 * g),
        "blue": (g > 95) & (b > 1.05 * g) & (r < 0.4 * g),
        "gold": (r > 120) & (g > 0.63 * r) & (g < 0.91 * r) & (b < 0.5 * r),
        "silver": (b > 85) & (r > 0.71 * b) & (r < 0.96 * b) & (g > 0.84 * b) & (g <= b),
        "ivory": (r > 60) & (g > 0.91 * r) & (g <= r) & (b > 0.8 * r) & (b < 0.965 * r),
        "dark": (r < 85) & (b > 1.34 * r) & (g > 1.16 * r) & (b < 2.7 * r) & (g < b),
    }


def components(mask, xyz, minimum=2, maximum=600):
    # Group adjacent surface samples. Reject depth discontinuities even when
    # neighboring pixels have the same color.
    ids = set(np.flatnonzero(mask).tolist())
    flat = xyz.reshape(-1, 3)
    w = mask.shape[1]
    while ids:
        group = [ids.pop()]
        for i in group:
            for j in (i - 1, i + 1, i - w, i + w, i - w - 1, i + w + 1, i - w + 1, i + w - 1):
                if j in ids and abs(flat[i, 2] - flat[j, 2]) < 20:
                    group.append(j)
                    ids.remove(j)
        if minimum <= len(group) <= maximum:
            q = flat[group]
            yield np.median(q, 0), float(np.linalg.norm(np.ptp(q, axis=0))), len(q)


PALETTE = {
    "scraper": "orange",
    "driver": "dark",
    "link": "ivory",
    "motor": "mint",
    "pin": "gold",
    "pad": "teal",
    "f1": "shoe",
    "f2": "shoe",
    "thumb": "shoe",
    "screw": "silver",
    "weight": "blue",
    "base": "gold",
}


def observe(ms, hands, imgs, depth, calibration, digest="", wrists=None):
    xyz = cloud(dict(z=depth, **calibration))
    x, y, z = xyz.transpose(2, 0, 1)
    # Robot reach envelope, not initial tool positions. Includes both trays.
    roi = (x > 100) & (x < 1200) & (abs(y) < 950) & (z > 720) & (z < 1180)
    masks = head_masks = colors(imgs[0])
    points = {}
    parts = {k: list(components(v & roi, xyz, 1)) for k, v in masks.items()}

    def candidates(color, lo, hi, count):
        return sorted(
            [(p, d, n) for p, d, n in parts[color] if lo <= d <= hi and n >= count],
            key=lambda a: -a[2],
        )

    def locate(name, rows):
        if rows:
            points[name] = rows[0][0]

    orange = candidates("orange", 48, 110, 12)
    # The long rectangular grip contrasts with the small circular driver cap.
    locate("scraper", sorted(orange, key=lambda r: abs(r[1] - 75)))
    caps = candidates("orange", 10, 53, 4)
    shafts = candidates("dark", 32, 130, 8)
    locate("driver", [a for a in shafts if any(np.linalg.norm(a[0] - b[0]) < 63 for b in caps)])
    yellow = masks["gold"] & roi & (imgs[0, :, :, 2] < 90)
    bed = list(components(yellow, xyz, 130, 5000))
    locate("bed", [a for a in bed if a[1] > 130])
    links = candidates("ivory", 24, 142, 5)
    if "bed" in points:
        links.sort(key=lambda a: np.linalg.norm(a[0] - points["bed"]))
    locate("link", links)
    locate("weight", candidates("blue", 30, 80, 12))
    if "weight" in points:
        # Visible upper face to nominal test block center.
        points["weight"] = points["weight"] - [0, 0, 20]
    locate("pad", candidates("teal", 13, 42, 3))
    locate("pin", candidates("gold", 10, 30, 2))
    gold = candidates("gold", 2, 32, 2)
    # Palm contacts appear in a group, the pin is isolated.
    clusters = [[b[0] for b in gold if np.linalg.norm(a[0] - b[0]) < 95] for a in gold]
    contacts = max(clusters, key=len, default=[])
    if len(contacts) >= 3:
        points["base"] = np.median(contacts, 0)
    shoes = candidates("shoe", 26, 82, 5)
    mint = candidates("mint", 5, 52, 2)
    paired = []
    for p, _, _ in shoes:
        grips = [q for q, _, _ in mint if np.linalg.norm(q - p) < 58]
        if grips:
            paired.append((p, np.mean(grips, 0)))
        elif "f2" not in points:
            points["f2"] = p
    # Identical prefitted fingers are assigned consistently by visible order.
    for name, (p, _) in zip(("f1", "thumb"), sorted(paired, key=lambda a: a[0][1], reverse=True)):
        points[name] = p
    locate("motor", [a for a in mint if all(np.linalg.norm(a[0] - p) > 58 for p, _ in paired)])
    screws = candidates("silver", 0, 11, 1)
    for i, (p, _, _) in enumerate(screws):
        points[f"screw{i}"] = p
    face=xyz[head_masks['teal']&(y>360)&(x>200)&(x<710)&(abs(z-785)<.7)]
    if len(face)>=2:
        points['pad_face']=(face.max(0)+face.min(0))/2-[0,0,2.5]
    from palm import points as locate_palm
    locate_palm(xyz,head_masks,points)
    palms = {}
    for side, im in zip(("right", "left"), imgs[1:]):
        masks = colors(im[84:156, 105:215])
        palms[side] = {name: int(masks[key].sum()) for name, key in PALETTE.items()}
    search = None
    if wrists is not None:
        # The legacy single-view detector remains available to archived,
        # uncalibrated regression fixtures only. Never promote it in live mode.
        points.pop("scraper", None)
        search = view(imgs, xyz, roi, calibration, wrists, colors(imgs[1])["orange"])
    if search is not None:
        from assembly33 import find_parts
        motors,shoes=find_parts(xyz,imgs[0],head_masks)
        floor=(abs(z-805)<1.5)&(y>0)&(y<310)&(x>180)&(x<730)
        white=xyz[floor&(imgs[0].min(2)>139)&(np.ptp(imgs[0],2)<33)]
        dark=xyz[(z>792)&(z<816)&(y>260)&(imgs[0][:,:,2]<54)&(imgs[0][:,:,0]<34)]
        rods=xyz[head_masks['gold']&(y>300)&(z>780.5)&(z<784.2)&(x>220)&(x<720)]
        search=replace(search,rods=rods,white=white,dark=dark,motors=motors,shoes=shoes,ivory=tuple(q for q,span,n in parts['ivory'] if 12<=span<=142 and n>=4))
    return Observation(ms, hands, points, palms, digest, search)
