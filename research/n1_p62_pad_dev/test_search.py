"""Sealed camera replay and static IK only. No episode, physics steps or file outputs."""

import json
import unittest
from dataclasses import replace
from unittest.mock import patch

import numpy as np
from goal_harness import Sample, rotation

import offline
from brain import Brain
from handle import Search
from live import ROOT, Camera, Plant, load, mj, verify

PAIR = ROOT.parent / "n1_paircheck" / "runs" / "pair01"
MODES = ("vision", "fusion25")


def render(camera, ms, qpos, hands):
    camera.ready.clear()
    camera.inbox.offer((ms, qpos.copy(), hands))
    if not camera.ready.wait(20):  # offline renderer watchdog only
        raise RuntimeError("camera unavailable")
    if camera.fault:
        raise camera.fault
    obs = camera.latest[0]
    assert obs.ms == ms
    return obs


def read_hands(e):
    return {
        s: Sample(**{k: np.asarray(v) for k, v in hand.items()})
        for s, hand in e["observation"]["hands"].items()
    }


class SealedViews(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        guard = patch.object(mj, "mj_step", side_effect=AssertionError("offline only"))
        guard.start()
        cls.addClassCleanup(guard.stop)
        m = cls.m = load()
        cls.frames = {}
        cls.camera = Camera(m)
        cls.camera.start()
        cls.addClassCleanup(cls.camera.join)
        cls.addClassCleanup(cls.camera.inbox.offer, None)
        for mode in MODES:
            folder = PAIR / mode
            proto, _ = offline.verify(folder)
            assert (proto["seed"], proto["mode"]) == (0, mode)
            es = list(map(json.loads, (folder / "events.jsonl").read_text().splitlines()))
            boundaries = {e["ms"]: e for e in es if e["event"] == "observe"}
            times = sorted(set(boundaries) | {e["image"] for e in es if e["event"] == "check"})
            trace = np.memmap(folder / "states.bin", "<f8", "r", shape=(es[-1]["ms"], m.nq + m.nu))
            frames = cls.frames[mode] = {}
            for t in times:
                q = trace[t - 1, : m.nq] if t else m.key("home").qpos
                hands = read_hands(boundaries[t]) if t in boundaries else {}
                o = frames[t] = render(cls.camera, t, q, hands)
                if t in boundaries:
                    assert o.digest == boundaries[t]["observation"]["digest"]
            cls.scan_q = trace[1318 - 1, : m.nq].copy()

    def test_seed_first_affects_alignment(self):
        # Stop at the first changed decision. Later v3 frames are not a
        # continuation of the v3.1 action, even if the two modes agree.
        estimates = []
        goals = []
        for mode, frames in self.frames.items():
            align = []
            for seed in (0, 1):
                brain = Brain(seed)
                scan = brain.decide(frames[0], None)
                self.assertEqual(scan.phase, "scan")
                goals.append(scan.goal)
                for ms, frame in frames.items():
                    if 0 < ms < 1318:
                        self.assertIsNone(brain.monitor(frame, scan))
                action = brain.decide(frames[1318], "achieved")
                self.assertEqual(action.phase, "align")
                action.goal.validate()
                self.assertFalse(brain.evidence)
                estimates.append(brain.pick)
                align.append(action.goal.xyz)
            self.assertFalse(np.array_equal(*align))
            print(mode, "estimate mm", estimates[-1], "align by seed", align)
        self.assertTrue(all(g == goals[0] for g in goals))
        for p in estimates:
            np.testing.assert_allclose(p, estimates[0])
        # Judge-only measurement, after all decisions have been made.
        d = mj.MjData(self.m)
        d.qpos[:] = self.scan_q
        mj.mj_forward(self.m, d)
        error = np.linalg.norm(estimates[0] - d.geom("grip").xpos * 1000)
        print("offline center error mm", error)
        self.assertLess(error, 5)

    def test_negative_controls(self):
        for frames in self.frames.values():
            # Actual palm-only visibility, left-hand yellow patch, a false
            # single-view detection and repeated identical head poses.
            self.assertGreater(frames[0].palms["left"]["scraper"], 90)
            self.assertLess(frames[1318].palms["right"]["scraper"], 6)
            self.assertGreater(len(frames[1318].search.palms["right"].rays), 100)
            for ms in (0, 1318, 2199, 2800):
                if ms in frames:
                    self.assertIsNone(Search().add(frames[ms]))
            s = Search()
            for i in (1, 2, 3):
                self.assertIsNone(s.add(replace(frames[400], ms=i)))
            self.assertIsNone(s.add(frames[1318]))
            s = Search()
            self.assertIsNone(s.add(frames[200]))
            self.assertIsNone(s.add(frames[400]))
            self.assertTrue(s.hypotheses)
            f = frames[1318]
            palm = f.search.palms["right"]
            shifted = replace(palm, origin=palm.origin + [200, 0, 0])
            wrong = replace(f.search, palms={"right": shifted})
            self.assertIsNone(s.add(replace(f, search=wrong)))
            self.assertIsNone(s.add(replace(f, ms=5000)))

    def static_view(self, plant, q0, g, ms):
        """Reproject a target pose, without integrating or changing the replay."""
        g.validate()
        plant.d.qpos[:] = q0
        mj.mj_forward(self.m, plant.d)
        angles, err = plant.inverse(g.side, np.array(g.xyz), rotation(g.rot))
        self.assertLess(err, 0.00045)
        q = q0.copy()
        q[plant.ids[g.side]] = angles
        for i, a in enumerate(g.aux.get("head", [])):
            q[self.m.joint(f"head_{i}").qposadr[0]] = a
        plant.d.qpos[:] = q
        mj.mj_forward(self.m, plant.d)
        hands = {side: plant.read(side) for side in plant.ids}
        return render(self.camera, ms, q, hands), q

    def test_static_rechecks_before_close(self):
        for mode, frames in self.frames.items():
            brain = Brain()
            scan = brain.decide(frames[0], None)
            for ms, frame in frames.items():
                if 0 < ms < 1318:
                    brain.monitor(frame, scan)
            align = brain.decide(frames[1318], "achieved")
            plant = Plant(self.m, None, mode, verify(mode, 0))
            o, q = self.static_view(plant, self.scan_q, align.goal, 4000)
            self.assertTrue(o.search.side_at(brain.pick))
            approach = brain.decide(o, "achieved")
            self.assertEqual(approach.phase, "approach")
            o, _ = self.static_view(plant, q, approach.goal, 5300)
            # Side-on contact moves the wrist camera closer. Verify both
            # calibrated bright-pixel coverage here and the former approach.
            bright = o.search.bright
            self.assertGreaterEqual(bright.votes(brain.pick), max(90, 0.55 * len(bright.rays)))
            bad = replace(bright, origin=bright.origin + [300, 0, 0])
            self.assertIsNone(brain.source(replace(o, search=replace(o.search, bright=bad))))
            old = replace(
                approach.goal, xyz=list(np.array(approach.goal.xyz) - 14 * brain.search.axes[2])
            )
            previous, _ = self.static_view(plant, q, old, 5350)
            self.assertTrue(previous.search.confirms(brain.pick))
            self.assertEqual(brain.decide(o, "achieved").phase, "close")
            self.assertFalse(brain.evidence)
            self.assertEqual(plant.steps, 0)

    def test_active_view_without_depth_history(self):
        for mode, frames in self.frames.items():
            brain = Brain()
            scan = brain.decide(frames[0], None)
            # Simulate missing intermediate images. Full palm support cannot
            # by itself authorize a grasp. A new viewing pose is required.
            move = brain.decide(frames[1318], "achieved")
            self.assertEqual(move.phase, "scan")
            g = move.goal
            g.validate()
            self.assertNotEqual(g.rot, scan.goal.rot)
            self.assertNotEqual(g.aux["head"], scan.goal.aux["head"])
            plant = Plant(self.m, None, mode, verify(mode, 0))
            o, _ = self.static_view(plant, self.scan_q, g, 2000)
            print(mode, "new pose support", o.search.summary())
            self.assertTrue(o.search.strips)
            self.assertGreater(max((hi - lo)[0] for lo, hi in o.search.strips), 55.0)
            self.assertEqual(brain.decide(o, "achieved").phase, "align")
            self.assertEqual(plant.steps, 0)


if __name__ == "__main__":
    unittest.main()
