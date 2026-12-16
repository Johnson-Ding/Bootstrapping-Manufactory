"""Geometry-only occlusion regressions, no sealed observations."""

import unittest
from types import SimpleNamespace
import numpy as np
from research.n1.handle import BASIS, Search, View, bearings, faces


def frame(ms, x, edges=None, pixels=64):
    image = np.zeros((240, 320, 3), np.uint8)
    image[116:124, 156:164] = [220, 120, 20]
    if pixels < 64:
        image[116:124, 156:164] = 0
        image[120, 160 : 160 + pixels] = [220, 120, 20]
    camera = dict(position=np.array([0, 0, 0.4]), rotation=np.eye(3), fovy=[60])
    palm = bearings(image, camera)
    strips = ()
    if edges:
        # A split side at y=-16, viewed from negative Y.
        points = np.array(
            [[u, -16, z] for u in np.linspace(*edges, 10) for z in (-15, 15)]
        )
        strips = tuple(faces(points @ BASIS))
    return SimpleNamespace(
        ms=ms, search=View(np.array([x, -250.0, 200.0]), strips, {"right": palm})
    )


class SearchChecks(unittest.TestCase):
    def test_occluded_views_then_palm(self):
        s = Search()
        self.assertIsNone(s.add(frame(0, 0, (-42, 8))))
        self.assertIsNone(s.add(frame(200, 25, (-8, 42), 0)))
        np.testing.assert_allclose(s.add(frame(400, 25)), np.zeros(3), atol=1e-8)
        self.assertIsNone(s.add(frame(300, 25)))
        self.assertIsNone(s.add(frame(1500, 25)))

    def test_rejects_stale_same_view_and_weak_evidence(self):
        for ms, x, edge, n in [
            (2600, 25, -8, 64),
            (200, 1, -8, 64),
            (200, 25, 7, 64),
            (200, 25, -8, 1),
        ]:
            with self.subTest(ms=ms, x=x, edge=edge, n=n):
                s = Search()
                s.add(frame(0, 0, (-42, 8)))
                self.assertIsNone(s.add(frame(ms, x, (edge, 42), n)))

    def test_palm_alone_is_not_a_location(self):
        s = Search()
        for t in (0, 200, 400):
            self.assertIsNone(s.add(frame(t, t)))
