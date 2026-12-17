"""Partial RGB-D side faces and calibrated palm bearings. No scene or object poses."""

from dataclasses import dataclass

import numpy as np

from viewpoints import calibration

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

    def votes(self, position, axes=BASIS):
        """Positive-distance ray intersections with the estimated grip volume."""
        if not len(self.rays):
            return 0
        offset = (position - self.origin) @ axes.T
        rays = self.rays @ BASIS @ axes.T
        with np.errstate(divide="ignore"):
            ends = (offset + np.array([-1, 1])[:, None, None] * (HALF + 3)) / rays
        near = np.maximum(0, ends.min(0).max(1))
        far = ends.max(0).min(1)
        return int((far > near).sum())


def bearings(im, cal, mask=None):
    y, x = np.where(chroma(im) if mask is None else mask)
    f = 120 / np.tan(np.deg2rad(cal["fovy"][0] / 2))
    rays = np.column_stack(((x - 159.5) / f, (119.5 - y) / f, -np.ones(len(y))))
    return Palm(1000 * cal["position"], rays @ cal["rotation"].reshape(3, 3).T @ BASIS.T)


@dataclass
class View:
    origin: np.ndarray
    strips: tuple
    palms: dict
    orange: np.ndarray | None = None
    blade: np.ndarray | None = None
    head: tuple | None = None
    offset: np.ndarray | None = None
    bright: Palm | None = None
    ivory: tuple = ()
    motors: tuple = ()
    shoes: tuple = ()
    white: np.ndarray | None = None
    rods: np.ndarray | None = None
    gold: Palm | None = None
    lip: float | None = None
    silver: Palm | None = None
    tray: dict | None = None
    deck: np.ndarray | None = None
    roof: Palm | None = None
    tab: Palm | None = None
    teal: np.ndarray | None = None
    patches: tuple = ()
    clevis: np.ndarray | None = None
    dark: np.ndarray | None = None

    def summary(self):
        return {
            "strips": self.strips,
            "head_mm": self.origin,
            "head_rad": self.head,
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

    def confirms(self, position, axes=BASIS):
        # A bright pixel, a single ray and an unrelated orange field are insufficient.
        return any(
            p.votes(position, axes) >= max(36, 0.55 * len(p.rays)) for p in self.palms.values()
        )


def view(images, cloud, roi, cal, wrists, bright=None):
    r, g, b = images[0].astype(float).transpose(2, 0, 1)
    blue = (b > 50) & (g > 0.63 * b) & (g < 0.91 * b) & (r < 0.44 * b)
    return View(
        1000 * cal["position"],
        tuple(faces(cloud[roi & chroma(images[0])])),
        {s: bearings(im, wrists[s]) for s, im in zip(("right", "left"), images[1:])},
        cloud[roi & chroma(images[0])],
        cloud[roi & blue],
        *calibration(cal["rotation"]),
        bearings(images[1], wrists["right"], bright),
    )


class Search:
    """Combine distinct head views within one search. Require a current palm match."""

    def __init__(self, hint=None):
        self.hint = hint
        self.axes = BASIS
        self.rotated = []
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
        if self.hint is not None and v.orange is not None:
            self.rotated = [(t, c, q) for t, c, q in self.rotated if obs.ms - t <= 2400]
            samples = v.orange[np.linalg.norm(v.orange - self.hint, axis=1) < 205]
            # Re-estimate the face after a fall. A partial second view must
            # overlap it. Repeated images and palm bearings alone cannot fit it.
            poses = []
            for _, origin, old in self.rotated:
                if np.linalg.norm(v.origin - origin) < 10:
                    continue
                pose = rotated_face(old, samples, v.origin)
                if pose is not None and v.confirms(*pose):
                    poses.append(pose)
            if len(samples) >= 18:
                self.rotated.append((obs.ms, v.origin, samples))
            if poses:
                centers = [p for p, _ in poses]
                if np.linalg.norm(np.ptp(centers, axis=0)) < 12:
                    self.position, self.axes = poses[-1]
                return self.position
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
        matches = [
            p
            for _, p in self.hypotheses
            if v.confirms(p) and (self.hint is None or np.linalg.norm(p - self.hint) < 205)
        ]
        if matches and np.linalg.norm(np.ptp(matches, axis=0)) < 12:
            self.axes = BASIS
            self.position = np.median(matches, axis=0)
        return self.position


def rotated_face(old, current, eye):
    """Fit the exposed upper face in two partial depth maps, in mm."""
    if min(len(old), len(current)) < 18 or max(len(old), len(current)) > 800:
        return None
    pts = np.vstack((old, current))
    # Deterministic plane consensus: different surfaces of the orange box
    # and isolated depth edges should not rotate the fitted normal.
    rng = np.random.default_rng(0)
    a, b, c = pts[rng.integers(len(pts), size=(3, 48))]
    normals = np.cross(a - b, c - b)
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)
    votes = abs(pts @ normals.T - (normals * b).sum(1)) < 0.8
    valid = (abs(normals[:, 2]) > 0.28) & (abs(normals[:, 2]) < 0.92)
    mask = votes[:, np.argmax(votes.sum(0) * valid)]
    if mask.sum() < max(40, len(pts) * 0.62):
        return None
    q = pts[mask]
    origin = q.mean(0)
    _, _, (axis, _, z) = np.linalg.svd(q - origin, full_matrices=False)
    if axis[2] < 0:
        axis = -axis
    if z[2] < 0:
        z = -z
    if z @ (eye - origin) <= 0 or not (0.28 < z[2] < 0.92) or axis[2] < 0.35:
        return None
    # Minimum-area oriented footprint, around the dominant long edge.
    angle = np.deg2rad(np.arange(-25, 26))
    x = np.outer(np.cos(angle), axis) + np.outer(np.sin(angle), np.cross(z, axis))
    y = np.cross(z, x)
    lengths = np.ptp(q @ x.T, axis=0)
    widths = np.ptp(q @ y.T, axis=0)
    i = np.argmin(lengths * widths)
    if not (76 <= lengths[i] <= 88 and 22 <= widths[i] <= 36 and x[i, 0] > 0):
        return None
    axes = np.array([x[i], y[i], z])
    local = q @ axes.T
    center = (local.min(0) + local.max(0)) / 2
    center[2] -= HALF[2]
    for part in (old, current):
        r = part @ axes.T - center
        inlier = r[abs(r[:, 2] - HALF[2]) < 1.2]
        if len(inlier) < 18 or np.ptp(inlier[:, 0]) < 30 or np.ptp(inlier[:, 1]) < 12:
            return None
        if np.mean(np.all(abs(r) <= HALF + 5, axis=1)) < 0.85:
            return None
    return center @ axes, axes
