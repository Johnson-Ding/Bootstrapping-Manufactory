"""Read-only reproduction of rejected v3.2 scan commands. No new episode."""

import hashlib
import json
import unittest
from dataclasses import replace
from itertools import combinations
from unittest.mock import patch

import numpy as np

import offline
import test_search
from brain import Brain
from live import ROOT, Camera, Plant, load, mj, verify
from retention import Retention
from runtime import Request
from test_search import MODES, read_hands, render
from viewpoints import (
    LIMITS,
    REVIEW,
    VIEWS,
    VISIBLE,
    Views,
    calibration,
    distinct,
    recovery_views,
)

PAIR = ROOT.parent / "n1_paircheck" / "runs_v32" / "pair01"


class HeadChecks(unittest.TestCase):
    static_view = test_search.SealedViews.static_view

    @classmethod
    def setUpClass(cls):
        guard = patch.object(mj, "mj_step", side_effect=AssertionError("static only"))
        guard.start()
        cls.addClassCleanup(guard.stop)
        m = cls.m = load()
        cls.camera = Camera(m)
        cls.camera.start()
        cls.addClassCleanup(cls.camera.join)
        cls.addClassCleanup(cls.camera.inbox.offer, None)
        cls.data = {}
        for mode in MODES:
            p = PAIR / mode
            for name, digest in json.loads((p / "seal.json").read_text()).items():
                assert hashlib.sha256((p / name).read_bytes()).hexdigest() == digest
            proto = json.loads((p / "freeze.json").read_text())
            assert (proto["mode"], proto["seed"], proto["version"]) == (mode, 0, "3.2")
            events = list(map(json.loads, (p / "events.jsonl").read_text().splitlines()))
            assert [e["event"] for e in events[-3:]] == ["end", "invalid", "closed"]
            assert events[-2]["reason"] == "ValueError('head_0_act')"
            q = np.memmap(p / "states.bin", "<f8", "r", shape=(events[-1]["ms"], m.nq + m.nu))
            samples = {e["ms"]: e for e in events if e["event"] == "observe"}
            decisions = {e["phase"]: e for e in events if e["event"] == "decision"}
            obs = {}
            for phase in ("unhook", "reseat", "reopen", "retreat", "end"):
                t = next(e["ms"] for e in events if e.get("phase") == phase or e["event"] == phase)
                o = render(cls.camera, t, q[t - 1, : m.nq], read_hands(samples[t]))
                assert o.digest == samples[t]["observation"]["digest"]
                obs[phase] = o
            cls.data[mode] = obs, q[-1, : m.nq].copy(), decisions

    def test_actual_axes_and_margins(self):
        m = self.m
        d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        for i, limits in enumerate(LIMITS):
            a = m.actuator(f"head_{i}_act")
            j = m.joint(a.trnid[0])
            np.testing.assert_equal(a.ctrlrange, limits)
            np.testing.assert_equal(j.range, limits)
            self.assertEqual(a.gear[0], 1)
            self.assertEqual(j.name, f"head_{i}")
        for mode, (obs, _, _) in self.data.items():
            plant = Plant(m, None, mode, verify(mode, 0))
            v = obs["end"].search
            for yaw in (-0.523, 0.523, 0):
                for pitch in (-0.35, 1.57, 0.92):
                    for i, x in enumerate((yaw, pitch)):
                        d.joint(f"head_{i}").qpos[:] = x
                    mj.mj_forward(m, d)
                    angles, offset = calibration(d.cam("head").xmat)
                    np.testing.assert_allclose(angles, [yaw, pitch], atol=1e-7)
                    np.testing.assert_allclose(
                        d.cam("head").xpos * 1000 - offset,
                        d.joint("head_0").xanchor * 1000,
                        atol=1e-6,
                    )
                    plant.validate_aux({"head": [yaw, pitch]})
            for bad in ((-0.524, 0.9), (0.524, 0.9), (0, -0.351), (0, 1.571)):
                with self.assertRaises(ValueError):
                    plant.validate_aux({"head": list(bad)})
            pivot = v.origin - v.offset
            for yaw in (
                -np.pi,
                -1,
                -0.524,
                -0.523,
                -0.50,
                -0.01,
                0,
                0.01,
                0.50,
                0.523,
                0.524,
                1,
                np.pi,
            ):
                hint = pivot + 500 * np.array([np.cos(yaw), np.sin(yaw), -0.75])
                targets = recovery_views(hint, v)
                self.assertAlmostEqual(targets[0][0], float(np.clip(yaw, -0.50, 0.50)))
                for grid in (targets, REVIEW, VIEWS, VISIBLE):
                    self.assertTrue(all(distinct(a, b) for a, b in combinations(grid, 2)))
                    for head in grid:
                        plant.validate_aux({"head": list(head)})

    def test_rejected_recovery(self):
        for mode, (obs, q, decisions) in self.data.items():
            # Preserve the invalid status. Reconstruct the hint from the
            # recorded approach intent and visible wrist displacement only.
            with self.assertRaisesRegex(ValueError, "invalid or incomplete"):
                offline.verify(PAIR / mode)
            plant = Plant(self.m, None, mode, verify(mode, 0))
            b = Brain()
            b.pick = np.array(decisions["approach"]["goal"]["xyz"]) - b.bias - [8, 0, -8]
            b.guard = Retention(obs["unhook"], b.pick, b.search.axes)
            b.guard.sample(obs["reseat"])
            b.recover(obs["reopen"], "controlled_regrasp")
            clear = b.decide(obs["retreat"], "achieved")
            self.assertEqual(clear.phase, "disengage")
            delta = clear.goal.xyz - obs["retreat"].hands["right"].xyz
            self.assertLess(delta[0], 0)
            self.assertEqual(delta[1], 0)
            self.assertGreaterEqual(delta[2], 0)
            # Replaying the very same wrist observation cannot establish
            # clearance. Check the legacy head command separately below.
            self.assertNotEqual(b.decide(obs["retreat"], "achieved").phase, "scan")
            hint = b.search.hint
            old = float(np.clip(np.arctan2(hint[1], max(1, hint[0])), -0.60, 0.60))
            with self.assertRaisesRegex(ValueError, "head_0_act"):
                plant.validate_aux({"head": [old, 0.92]})
            o = obs["end"]
            a = b.scan(o, "scraper")
            self.assertEqual(a.phase, "scan")
            print(mode, "rejected yaw", old, "replacement", a.goal.aux["head"])
            for i in range(6):
                a.goal.validate()
                plant.validate_aux(a.goal.aux)
                o, q = self.static_view(plant, q, a.goal, o.ms + 700)
                np.testing.assert_allclose(o.search.head, a.goal.aux["head"], atol=0.035)
                a = b.decide(o, "achieved")
                self.assertEqual(len(b.views.seen), i + 1)
                if isinstance(a, Request) or a.phase != "scan":
                    break
            print(
                mode,
                "static recovery",
                len(b.views.seen),
                a.kind if isinstance(a, Request) else a.phase,
            )
            self.assertTrue(all(distinct(a, b) for a, b in combinations(b.views.seen, 2)))
            if isinstance(a, Request):
                self.assertEqual(a.kind, "blocked")
                self.assertEqual(len(b.views.seen), 6)
                self.assertEqual(a.evidence, tuple(b.views.seen))
            else:
                self.assertEqual(a.phase, "align")
            self.assertFalse(b.evidence)
            self.assertEqual(plant.steps, 0)

    def test_failed_repeated_and_stale_views(self):
        for obs, _, _ in self.data.values():
            o = obs["end"]
            for targets in (VIEWS, VISIBLE, REVIEW, recovery_views(o.hands["right"].xyz, o.search)):
                sweep = Views()

                def observed(head, t, o=o):
                    return replace(o, ms=t, search=replace(o.search, head=head))

                for status in ("timeout", "replan"):
                    _, head = sweep.select(o, targets)
                    sweep.finish(observed(head, o.ms + 100), status)
                _, head = sweep.select(o, targets)
                sweep.finish(observed(head, o.ms), "achieved")
                for _ in range(8):
                    sweep.select(o, targets)
                    sweep.finish(replace(o, ms=o.ms + 100), "achieved")
                self.assertEqual(sweep.seen, [])
                _, head = sweep.select(o, targets)
                real = observed(head, o.ms + 100)
                sweep.finish(real, "achieved")
                for _ in range(8):
                    sweep.select(real, targets)
                    sweep.finish(replace(real, ms=real.ms + 100), "achieved")
                self.assertEqual(sweep.seen, [head])


if __name__ == "__main__":
    unittest.main()
