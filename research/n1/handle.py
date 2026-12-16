"""Partial RGB-D side faces and calibrated palm bearings. No scene or object poses."""

from dataclasses import dataclass

import numpy as np

# Nominal 84 x 32 x 30 mm rectangular grip, along the diagonal of the
# existing -45 degree grasp. Deliberately reject rotations outside this family.
C = np.sqrt(0.5)
BASIS = np.array([[C, 0, C], [0, 1, 0], [-C, 0, C]])
HALF = np.array([42.0, 16.0, 15.0])


def chroma(im):
    # Ratio of diffuse channels is stable on both bright and shadowed faces.
    r, g, b = im.astype(np.float32).transpose(2, 0, 1)
    return (r >= 20) & (g > 0.43 * r) & (g < 0.66 * r) & (b < 0.18 * r)


def faces(points):
    """Keep visible strips, even if occlusion divides the long edge in two."""
    if len(points) < 12:
        return
    pts = points @ BASIS.T
    ordered = pts[pts[:, 1].argsort()]
    for face in np.split(ordered, np.where(np.diff(ordered[:, 1]) > 1.5)[0] + 1):
        if len(face) < 12 or np.ptp(face[:, 1]) > 3:
            continue
        # Work in physical units. Separate unrelated objects at similar depth.
        remaining = face
        while len(remaining) >= 12:
            delta = abs(remaining - remaining[0])
            mask = (delta[:, 0] < 95) & (delta[:, 2] < 40)
            cluster, remaining = remaining[mask], remaining[~mask]
            if len(cluster) < 12:
                continue
            lo, hi = cluster.min(0), cluster.max(0)
            length, _, height = hi - lo
            if 18 <= length <= 90 and 8 <= height <= 35:
                yield lo, hi


@dataclass
class Palm:
    origin: np.ndarray
    rays: np.ndarray

    def votes(self, position):
        """Positive-distance ray intersections with the estimated grip volume."""
        if not len(self.rays):
            return 0
        offset = (position - self.origin) @ BASIS.T
        with np.errstate(divide="ignore"):
            ends = (offset + np.array([-1, 1])[:, None, None] * (HALF + 3)) / self.rays
        near = np.maximum(0, ends.min(0).max(1))
        far = ends.max(0).min(1)
        return int((far > near).sum())


def bearings(im, cal):
    y, x = np.where(chroma(im))
    f = 120 / np.tan(np.deg2rad(cal["fovy"][0] / 2))
    rays = np.column_stack(((x - 159.5) / f, (119.5 - y) / f, -np.ones(len(y))))
    return Palm(1000 * cal["position"], rays @ cal["rotation"].reshape(3, 3).T @ BASIS.T)


@dataclass
class View:
    origin: np.ndarray
    strips: tuple
    palms: dict

    def summary(self):
        return {
            "strips": self.strips,
            "head_mm": self.origin,
            "full_pixels": {s: len(p.rays) for s, p in self.palms.items()},
        }

    def side_at(self, position):
        """Check whether the previous grip is still at its pick location."""
        center = position @ BASIS.T
        for lo, hi in self.strips:
            side = (lo[1] + hi[1]) / 2
            extent = np.maximum(abs(lo - center), abs(hi - center))
            if abs(abs(side - center[1]) - HALF[1]) <= 4 and np.all(extent <= HALF + 5):
                return True
        return False

    def confirms(self, position):
        # A bright pixel, a single ray and an unrelated orange field are insufficient.
        return any(p.votes(position) >= max(36, 0.55 * len(p.rays)) for p in self.palms.values())


def view(images, cloud, roi, cal, wrists):
    return View(
        1000 * cal["position"],
        tuple(faces(cloud[roi & chroma(images[0])])),
        {s: bearings(im, wrists[s]) for s, im in zip(("right", "left"), images[1:])},
    )


class Search:
    """Combine distinct head views within one search. Require a current palm match."""

    def __init__(self):
        self.history = []
        self.hypotheses = []
        self.last = -1
        self.position = None

    def add(self, obs):
        if obs.ms <= self.last:
            return self.position if obs.ms == self.last else None
        self.last = obs.ms
        self.position = None
        v = obs.search
        self.history = [(t, c, low, high) for t, c, low, high in self.history if obs.ms - t <= 2400]
        found = []
        for t, c, low, high in self.history:
            for lo, hi in v.strips:
                if np.linalg.norm(v.origin - c) < 10:
                    continue
                # Observations must agree on one lateral plane and the extent
                # of a single tool, with overlap along its long dimension.
                span = np.maximum(hi, high) - np.minimum(lo, low)
                if not (68 <= span[0] <= 90 and span[1] <= 3 and 15 <= span[2] <= 35):
                    continue
                if min(hi[0], high[0]) - max(lo[0], low[0]) < 8:
                    continue
                center = (np.maximum(hi, high) + np.minimum(lo, low)) / 2
                center[1] += np.sign(center[1] - v.origin[1]) * HALF[1]
                found.append(center @ BASIS)
        self.history.extend((obs.ms, v.origin, lo, hi) for lo, hi in v.strips)
        # The palm may only see the candidate after the wrist clears the occluder.
        self.hypotheses = [(t, p) for t, p in self.hypotheses if obs.ms - t <= 1200]
        self.hypotheses.extend((obs.ms, p) for p in found)
        matches = [p for _, p in self.hypotheses if v.confirms(p)]
        if matches and np.linalg.norm(np.ptp(matches, axis=0)) < 12:
            self.position = np.median(matches, axis=0)
        return self.position
