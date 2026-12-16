"""Synthetic v3.2 observations only. No station or recorded images."""

from dataclasses import replace
import unittest
import numpy as np
from research.n1.brain import Brain
from research.n1.checks import SensorRig
from research.n1.handle import BASIS, View, rotated_face
from research.n1.retention import Retention

PICK = np.array([480.0, -250.0, 900.0])


def frame(ms=200, z=0, edge=0):
    rig = SensorRig(False)
    rig.capture()
    o = rig.latest
    s = replace(
        o.hands["right"], xyz=PICK + [0, 0, z], flex=np.zeros(3), load=np.zeros(3)
    )
    blade = (
        None
        if edge is None
        else PICK
        + np.array(
            [
                [232 + x, y, -67 + edge]
                for x in np.linspace(-40, 40, 10)
                for y in (-20, 20)
            ]
        )
    )
    return replace(
        o,
        ms=ms,
        points={},
        search=View(np.zeros(3), (), {}, blade=blade),
        hands={**o.hands, "right": s},
        palms={"right": {"scraper": 120}, "left": {}},
    )


def closed():
    b = Brain()
    b.pick = PICK.copy()
    b.move(frame(), "close", grip=0.135)
    return b, b.decide(frame(), "achieved")


class RetentionTests(unittest.TestCase):
    def test_clearance(self):
        g = Retention(frame(), PICK, BASIS)
        g.sample(frame(500, 55, 55))
        self.assertFalse(g.clear(999))
        g.sample(frame(1000, 55, 55))
        self.assertTrue(g.clear(1000))

    def test_pivot_and_hidden(self):
        g = Retention(frame(), PICK, BASIS)
        self.assertEqual(g.sample(frame(500, 55, 0)), "sliding")
        self.assertEqual(g.sample(frame(500, 55, 55)), "sliding")
        self.assertEqual(g.count, 1)
        self.assertEqual(g.sample(frame(1100, 55, None)), "edge_hidden")
        self.assertFalse(g.clear(1100))

    def test_early_settle_requires_review(self):
        b, a = closed()
        self.assertEqual(a.phase, "settle")
        b.monitor(frame(300), a)
        self.assertEqual(b.decide(frame(350), "achieved").phase, "review")
        self.assertFalse(b.evidence)

    def test_feed_then_lift(self):
        g = Retention(frame(), PICK, BASIS)
        g.sample(frame())
        self.assertEqual(g.advance(frame())[0], "unhook")
        g.sample(frame(400, 3, 0))
        phase, goal, _, speed = g.advance(frame(400, 3, 0))
        self.assertEqual((phase, speed), ("unhook", 20))
        np.testing.assert_allclose(goal, PICK + [3, 0, 6])
        g.sample(frame(600, 6, 6))
        phase, goal, _, _ = g.advance(frame(600, 6, 6))
        self.assertEqual(phase, "lift")
        np.testing.assert_allclose(goal, PICK + [0, 0, 30])

    def test_interrupted_unhook(self):
        b, a = closed()
        self.assertEqual(a.phase, "settle")
        a = b.decide(frame(500), "achieved")
        self.assertEqual(a.phase, "unhook")
        np.testing.assert_allclose(a.goal.xyz, PICK + [4, 0, 3])
        review = b.decide(frame(600), "replan")
        self.assertEqual(review.phase, "review")
        b.monitor(frame(800), review)
        self.assertEqual(b.decide(frame(1000), "achieved").phase, "reseat")

    def test_loss_preserves_last_hint(self):
        b, _ = closed()
        b.guard.sample(frame(400, 55, 55))
        self.assertEqual(b.recover(frame(600), "lost_visual").phase, "reopen")
        self.assertFalse(b.held)
        self.assertIsNone(b.pick)
        np.testing.assert_allclose(b.search.hint, PICK + [0, 0, 55])

    def test_two_partial_faces(self):
        pts = (
            np.array(
                [
                    [x, y, 15.0]
                    for x in np.linspace(-42, 42, 17)
                    for y in np.linspace(-16, 16, 7)
                ]
            )
            @ BASIS
            + PICK
        )
        center, axes = rotated_face(pts[:84], pts[35:], PICK + 300 * BASIS[2])
        np.testing.assert_allclose(center, PICK, atol=1)
        np.testing.assert_allclose(axes, BASIS, atol=0.02)
