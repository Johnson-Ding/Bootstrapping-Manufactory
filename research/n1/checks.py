"""Local regressions only. No Home episode or live rendering."""

import os
import tempfile
import unittest
from pathlib import Path

import numpy as np
from .servo import Sample

from .brain import GRAPH, Brain
from .commands import Commands
from .segments import Segments
from .perception import Observation, observe
from .runtime import Request, Session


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
                sum(
                    e.get("reason") == reason and e["event"] == "return"
                    for e in rec.events
                ),
                7,
            )
            approaches = [e["goal"]["xyz"] for e in moves if e["phase"] == "approach"]
            np.testing.assert_allclose(
                approaches[-1], io.drops[-1] + [8, 0, -8] + b.bias + 14 * np.array([-1, 0, 1]) / np.sqrt(2)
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

    def test_color_and_occlusion(self):
        imgs = np.zeros((3, 240, 320, 3), dtype=np.uint8)
        depth = np.full((240, 320), 0.5)
        calib = dict(position=np.array([0.5, 0, 1.4]), rotation=np.eye(3), fovy=[60])
        imgs[:, 115:125, 144:176] = [240, 158, 12]
        frame = observe(0, {}, imgs, depth, calib)
        np.testing.assert_allclose(frame.points["scraper"], [500, 0, 900], atol=2)
        self.assertEqual(frame.palms["right"]["scraper"], 320)
        imgs[:] = 0
        self.assertNotIn("scraper", observe(1, {}, imgs, depth, calib).points)

    def test_full_sequence_with_recovery(self):
        from .fixture import Bench

        required = {
            "scrape",
            "remove",
            "motor",
            "link",
            "pin",
            "pad",
            "bend",
            "touch",
            "straighten",
            "f1",
            "f2",
            "thumb",
            "rest",
            "present",
            "load",
            "release",
            *(f"{k}{i}" for k in ("seat", "tight") for i in range(6)),
        }
        for (_, seed), mode in product(enumerate(range(6)), ("vision", "fusion25")):
            with self.subTest(mode=mode, seed=seed):
                plant = MockPlant(mode)
                bench = Bench(plant)
                brain = Brain(seed)
                obs, last = bench.snapshot(hidden={"scraper"}), None
                dropped = replanned = False
                log = []
                for _ in range(350):
                    action = brain.decide(obs, last)
                    if isinstance(action, Request):
                        self.assertEqual(action.kind, "submit", (action, log[-8:]))
                        self.assertEqual(set(brain.evidence), required)
                        self.assertTrue(brain.authorize(action, obs.ms))
                        self.assertEqual(log[-1], ("release", "verify_complete"))
                        break
                    self.assertIsInstance(action, Move)
                    action.goal.validate()
                    step = brain.stage, action.phase
                    log.append(step)
                    forged = Request("submit", "released", tuple(sorted(required)))
                    self.assertFalse(brain.authorize(forged, obs.ms), step)
                    if not replanned and step == ("scrape", "preinsert"):
                        replanned = True
                        last = "replan"
                        continue
                    drop = not dropped and step == ("motor", "lift")
                    obs = bench.respond(action, drop)
                    last = brain.monitor(obs, action) or "achieved"
                    if drop:
                        dropped = True
                        self.assertEqual(
                            last, "lost_visual" if mode == "vision" else "lost_pressure"
                        )
                        self.assertEqual(set(brain.evidence), {"scrape", "remove"})
                else:
                    self.fail(f"did not reach confirmation, last decisions {log[-12:]}")
                self.assertEqual(log[0], ("scrape", "scan"))
                self.assertTrue(replanned and dropped)
                self.assertIn(("scrape", "detour"), log)
                self.assertIn(("remove", "put_down"), log)
                self.assertIn(("motor", "reopen"), log)
                order = [
                    ("remove", "put_down"),
                    ("motor", "reopen"),
                    ("motor", "place"),
                    ("link", "place"),
                    ("pin", "place"),
                    ("pad", "place"),
                    ("bend", "bend"),
                    ("touch", "touch"),
                    ("straighten", "straighten"),
                    ("rest", "rest"),
                    ("present", "place"),
                    ("load", "load"),
                    ("release", "release"),
                ]
                indices = [log.index(entry) for entry in order]
                self.assertEqual(indices, sorted(indices))
                for i in range(6):
                    shoe = ("f1", "f2", "thumb")[i // 2]
                    self.assertLess(
                        log.index((shoe, "place")), log.index((f"seat{i}", "place"))
                    )
                    self.assertLess(
                        log.index((f"seat{i}", "place")),
                        log.index((f"tight{i}", "drive")),
                    )
                    self.assertLess(
                        log.index((f"tight{i}", "drive")), log.index(("rest", "rest"))
                    )
                self.assertEqual(plant.steps, 0)
                self.assertEqual(
                    log.count(("motor", "close")),
                    2,
                    "one induced drop should need only one extra close",
                )


from itertools import product
from .runtime import Move
from .pressure import adc, normal


class MockPlant(SensorRig):
    def __init__(self, mode):
        super().__init__(mode == "fusion25")
        self.d = type("Sensors", (), {})()
        self.d.sensordata = np.zeros(24)

    def channels(self):
        return adc(normal(self.d.sensordata)) if self.touch else np.zeros(6)
