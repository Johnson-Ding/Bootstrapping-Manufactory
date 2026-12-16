"""Portable head motion checks with synthetic camera geometry."""

from dataclasses import replace
from itertools import combinations
from types import SimpleNamespace
import unittest

import numpy as np
from research.n1.brain import Brain
from research.n1.viewpoints import (
    LIMITS,
    REVIEW,
    VIEWS,
    VISIBLE,
    Views,
    calibration,
    distinct,
    recovery_views,
)
from tests.test_retention import frame


class TestRecovery(unittest.TestCase):
    def test_pivot_and_margins(self):
        pivot = np.array([330.0, -75.0, 1200.0])
        for yaw, pitch in REVIEW + VIEWS + VISIBLE:
            c, s = np.cos(yaw), np.sin(yaw)
            f = np.array([c, s, 0])
            up = np.array([0, 0, 1])
            u = np.sin(pitch) * f + np.cos(pitch) * up
            back = -np.cos(pitch) * f + np.sin(pitch) * up
            head, offset = calibration(np.column_stack(([s, -c, 0], u, back)))
            np.testing.assert_allclose(head, (yaw, pitch))
            view = SimpleNamespace(origin=pivot + 55 * u - 90 * back, offset=offset)
            for bearing in np.linspace(-2, 2, 41):
                hint = pivot + [200 * np.cos(bearing), 200 * np.sin(bearing), -280]
                grid = recovery_views(hint, view)
                self.assertAlmostEqual(grid[0][0], np.clip(bearing, -0.50, 0.50))
                self.assertTrue(all(distinct(a, b) for a, b in combinations(grid, 2)))
                for target in grid:
                    for x, (lo, hi) in zip(target, LIMITS):
                        self.assertTrue(lo < x < hi)

    def test_scan_near_both_stops(self):
        o = frame()
        view = replace(
            o.search, offset=np.zeros(3), palms={"right": SimpleNamespace(rays=())}
        )
        o = replace(o, search=view)
        for sign in (-1, 1):
            b = Brain()
            b.search.hint = np.array([400.0, sign * 600, 890])
            targets = []
            for i in range(6):
                a = b.scan(o, "scraper")
                target = tuple(a.goal.aux["head"])
                self.assertLessEqual(abs(target[0]), 0.50)
                targets.append(target)
                o = replace(o, ms=o.ms + 200, search=replace(view, head=target))
                b.views.finish(o, "achieved")
            self.assertEqual(len(set(targets)), 6)
            self.assertEqual(b.views.seen, targets)

    def test_failed_stale_duplicate_or_off_target(self):
        v = Views()

        def obs(ms, head=None):
            return SimpleNamespace(ms=ms, search=SimpleNamespace(head=head))

        for status, t, shift in (
            ("replan", 300, 0),
            ("achieved", 200, 0),
            ("achieved", 300, 0.1),
        ):
            _, h = v.select(obs(200), VIEWS)
            v.finish(obs(t, (h[0] + shift, h[1])), status)
            self.assertEqual(v.seen, [])
        _, h = v.select(obs(400), VIEWS)
        v.finish(obs(600, h), "achieved")
        v.pending = (600, h)
        v.finish(obs(800, h), "achieved")
        self.assertEqual(v.seen, [h])
