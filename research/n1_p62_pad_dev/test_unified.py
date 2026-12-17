"""Local regressions only. No Home episode or live rendering."""

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np
from goal_harness import Sample

from brain import GRAPH, Brain
from live import Commands, F, probe
from offline import Segments
from perception import Observation, observe
from runtime import Request, Session


class Sink:
    def __init__(self):
        self.events = []

    def note(self, t, event, **fields):
        self.events.append(dict(ms=t, event=event, **fields))


class SensorRig:
    """Synthetic moving wrist and falling tool. No access to brain, task or decisions."""

    fault = latest = None

    def __init__(self, touch):
        self.steps = 0
        self.ctrl = np.zeros(1)
        self.touch = touch
        self.xyz = np.array([565.0, -120.0, 955.0])
        self.R = np.eye(3)
        self.flex = np.full(3, -0.16)
        self.tool = np.array([485.0, -310.0, 880.0])
        self.attached = False
        self.drops = []
        self.captures = []
        self.calls = 0

    def read(self, side):
        load = np.ones(3) * 25 if self.touch and self.attached else np.zeros(3)
        return Sample(self.xyz.copy(), self.R.copy(), self.flex.copy(), load)

    def residual(self):
        self.calls += 1
        return np.zeros(3)

    def validate_aux(self, a):
        return {}

    def control(self, side, p, R, f, aux, v, closing):
        self.p, self.R, self.flex = p, R, f
        return True

    def advance(self):
        self.steps += 1
        self.xyz = self.p.copy()
        if min(self.flex) < 0:
            self.attached = False
        if (
            not self.attached
            and min(self.flex) > 0.09
            and np.linalg.norm(self.xyz - self.tool) < 17
        ):
            self.origin = self.tool.copy()
            self.attached = True
        if self.attached:
            self.tool = self.xyz.copy()
            if self.xyz[2] - self.origin[2] > 25 and len(self.drops) < 7:
                self.attached = False
                self.tool = self.origin + [5, 8, -2]
                self.drops.append(self.tool.copy())

    def capture(self):
        self.captures.append(self.steps)
        palms = {"right": {"scraper": 500 if self.attached else 0}, "left": {}}
        self.latest = Observation(
            self.steps,
            {"right": self.read("right"), "left": self.read("left")},
            {"scraper": self.tool.copy(), "link": np.array([800.0, 110.0, 910.0])},
            palms,
        )


class Regression(unittest.TestCase):
    def test_repeated_loss_in_same_scene(self):
        for touch in (False, True):
            io, rec, b = SensorRig(touch), Sink(), Brain()

            def commands(b=b):
                if b.phase == "preinsert":
                    return ("stop",)
                return ()

            s = Session(io, rec, b, commands)
            s.started -= 3000
            io.steps = 62000
            for i in range(110000):  # test watchdog only
                s.tick()
                if s.end:
                    break
            self.assertEqual(s.end, "user_stop")
            self.assertEqual(len(io.drops), 7)
            self.assertTrue(io.attached)
            moves = [e for e in rec.events if e["event"] == "decision"]
            self.assertEqual(sum(e["phase"] == "close" for e in moves), 8)
            self.assertEqual(sum(e["phase"] == "steady" for e in moves), 1)
            reason = "lost_pressure" if touch else "lost_visual"
            self.assertEqual(
                sum(e.get("reason") == reason and e["event"] == "return" for e in rec.events), 7
            )
            approaches = [e["goal"]["xyz"] for e in moves if e["phase"] == "approach"]
            np.testing.assert_allclose(
                approaches[-1],
                io.drops[-1] + [8, 0, -8] + b.bias + 14 * np.array([-1, 0, 1]) / np.sqrt(2),
            )
            self.assertEqual(
                [e["ms"] for e in rec.events if e["event"] == "progress"],
                list(range(62200, io.steps + 1, 200)),
            )
            self.assertTrue(any(e["event"] == "check" for e in rec.events))
            self.assertGreater(io.calls, 100)
            self.assertEqual(b.evidence, {})

    def test_timeout_replan_and_false_submission(self):
        io, rec, b = SensorRig(False), Sink(), Brain()
        s = Session(io, rec, b)
        for _ in range(18):
            s.tick()
            self.assertIsNotNone(s.move)
            s.request(Request("submit", "release", tuple(GRAPH)), "policy")
            self.assertIsNone(s.end)
            io.steps += s.move.goal.timeout
            s.tick()
            self.assertEqual(s.last, "timeout")
            self.assertFalse(b.evidence)
        self.assertEqual(s.seq, 18)

    def test_real_input_pipe_and_cancel(self):
        with tempfile.TemporaryDirectory() as path:
            c = Commands(Path(path))
            fd, w = os.pipe()
            c.fd = fd
            try:
                os.write(w, b"submit\n")
                os.close(w)
                io, rec = SensorRig(False), Sink()
                session = Session(io, rec, Brain(), c)
                session.tick()
                session.tick()
                self.assertEqual(rec.events[0]["result"], "rejected")
                self.assertTrue(any(e.get("value") == "EOF" for e in rec.events))
                self.assertIsNone(session.end)
                c.cancel.touch()
                session.tick()
                self.assertEqual(session.end, "user_stop")
                self.assertEqual(io.steps, 1)
            finally:
                os.close(fd)

    def test_fault_and_limits(self):
        io, rec = SensorRig(True), Sink()
        s = Session(io, rec, Brain(), limit_ms=17)
        self.assertEqual(s.run(), "explicit_limit")
        self.assertEqual(io.steps, 17)
        s = Session(io, rec, Brain())
        io.fault = RuntimeError("camera")
        with self.assertRaisesRegex(RuntimeError, "camera"):
            s.run()
        self.assertEqual(s.end, "infrastructure")

    def test_occlusion_and_kinematic_block(self):
        io = SensorRig(False)
        io.capture()
        b = Brain()
        io.latest.points.clear()
        a = b.decide(io.latest, None)
        heads = set()
        while not isinstance(a, Request):
            self.assertEqual(a.phase, "scan")
            heads.add(tuple(a.goal.aux["head"]))
            self.assertLess(len(heads), 20)
            a = b.decide(io.latest, "achieved")
        self.assertTrue(b.authorize(a, io.steps))
        self.assertEqual(a.kind, "blocked")
        self.assertGreater(len(heads), 1)

    def test_archived_rgbd_no_state(self):
        for ms in (0, 1954, 6066, 8516):
            folder = F / "25001/run/vision" / f"{ms:08d}"
            with np.load(folder / "head.npz") as d:
                imgs = np.stack(
                    [d["rgb"], *(np.load(folder / (s + ".npz"))["rgb"] for s in ("right", "left"))]
                )
                o = observe(
                    ms, {}, imgs, d["z"], {k: d[k] for k in ("position", "rotation", "fovy")}
                )
            if ms == 1954:
                self.assertIn("scraper", o.points)
                self.assertIn("link", o.points)
            elif ms >= 6066:
                self.assertNotIn("scraper", o.points)
                self.assertGreater(o.palms["right"]["scraper"], 100)

    def test_drop_regrasp_segments(self):
        log = Segments()
        for t in range(1, 2001):
            k = (t - 1) % 1000
            held = k < 650
            p = np.array([40.0 if k > 350 else 0.0, 0.0, 20.0 if k >= 100 else 0.0])
            log.add(t, p, p, p[2], held, held, held, t > 1650)
        self.assertEqual([r["grip"] for r in log.rows], [100, 1100])
        self.assertEqual([r["drop"] for r in log.rows], [651, None])
        self.assertEqual([r["place"] for r in log.rows], [None, 1950])

    def test_real_controller_probe(self):
        for mode in ("vision", "fusion25"):
            self.assertEqual(probe(mode)["steps"], 0)


if __name__ == "__main__":
    unittest.main()
