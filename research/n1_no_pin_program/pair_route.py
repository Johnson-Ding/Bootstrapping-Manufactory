"""Offline checks via pair.py. Never call episode, start cameras or advance physics."""
import hashlib
import inspect
from itertools import product
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from pair import HERE, HOME, MODEL, SCENE, WEIGHT, MODES, PAIRS, UNIFIED, commands, sha
from nail_model import load, mj, path, stamp
from perception import Observation, observe
from runtime import Move, Request, Session
from goal_harness import Goal, Sample


class Manifest(unittest.TestCase):
    def test_pairs(self):
        self.assertEqual(PAIRS, tuple(enumerate(range(6), 1)))
        dirs = set()
        for pair, seed in PAIRS:
            for probe in (True, False):
                for mode, args in zip(MODES, commands(pair, probe), strict=True):
                    common = ["sh", "experiments/n1_unified/env.sh", "live.py",
                              "--mode", mode, "--seed", str(seed)]
                    if probe:
                        self.assertEqual(args, common + ["--probe"])
                    else:
                        self.assertEqual(args[:-1], common + ["--out"])
                        dirs.add(args[-1])
        self.assertEqual(len(dirs), 12)

    def test_home(self):
        self.assertEqual(sha(path("Maker")), SCENE)
        self.assertEqual(sha(Path("m4lite/checkpoints/best.pt")), WEIGHT)
        m = load()
        self.assertEqual(stamp(m), MODEL)
        self.assertEqual(m.opt.timestep, .001)
        self.assertFalse(m.sensor_cutoff[:12].any())
        d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        self.assertEqual(hashlib.sha256(np.r_[d.qpos,d.qvel,d.ctrl].tobytes()).hexdigest(), HOME)
        self.assertEqual(d.time, 0)

    def test_occluded_frame(self):
        imgs = np.zeros((3, 240, 320, 3), np.uint8)
        z = np.ones((240, 320), np.float32)
        calib = dict(position=[.5, 0., 1.9], rotation=np.eye(3), fovy=[60.])
        imgs[:, 110:119, 150:164] = [247, 140, 20]
        visible = observe(0, {}, imgs, z, calib)
        self.assertIn("scraper", visible.points)
        imgs.fill(0)
        hidden = observe(200, {}, imgs, z, calib)
        self.assertFalse(hidden.points)
        for side in ("right", "left"):
            self.assertGreater(visible.palms[side]["scraper"], 0)
            self.assertFalse(any(hidden.palms[side].values()))


class Sink:
    def __init__(self):
        self.events = []

    def note(self, ms, event, **kw):
        self.events.append(dict(ms=ms, event=event, **kw))


class SessionSignals(unittest.TestCase):
    def test_submit_and_local_returns(self):
        # Isolate Session's transport. No application policy or simulated physics here.
        for trigger in ("replan", "timeout", "target_lost", "slip"):
            with self.subTest(trigger=trigger):
                rec = Sink()
                io = Mock(steps=0, fault=None, ctrl=np.zeros(3))
                io.latest = Observation(0, {}, {}, {})
                io.read.return_value = Sample(np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3))
                io.validate_aux.return_value = {}
                io.control.return_value = False
                io.residual.return_value = np.zeros(3)
                brain = Mock(stage="test", evidence=())
                goal = Goal("right", [50, 0, 0], [0]*3, [0.]*3, 100)
                brain.decide.side_effect = ["submit", Move("test", goal), Move("retry", goal)]
                session = Session(io, rec, brain, commands=lambda: ("submit",))
                session.tick()
                brain.reconsider.assert_called_once()
                brain.authorize.assert_not_called()
                session.tick()
                self.assertEqual(session.seq, 1)
                if trigger == "timeout":
                    io.steps = goal.timeout
                if trigger in ("target_lost", "slip"):
                    io.steps = 1
                    io.latest = Observation(1, {}, {}, {})
                    brain.monitor.return_value = trigger
                session.tick()
                self.assertEqual(session.last, trigger)
                io.latest = Observation(io.steps, {}, {}, {})
                session.tick()
                brain.decide.assert_called_with(io.latest, trigger)
                self.assertEqual(session.seq, 2)
                self.assertIsNone(session.end)
                io.advance.assert_not_called()
                requests = [e for e in rec.events if e["event"] == "request"]
                self.assertEqual({e["source"] for e in requests}, {"external", "policy"})
                self.assertTrue(all(e["result"] == "rejected" for e in requests))


class PairedPlant(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import live
        cls.live = live
        cls.model = load()

    def test_protocol(self):
        import runtime
        self.assertIs(self.live.Session, runtime.Session)
        for name in ("live.py", "runtime.py", "perception.py"):
            self.assertTrue((UNIFIED / name).is_file(), name)
        source = Path(inspect.getfile(self.live.Brain)).resolve()
        self.assertEqual(source.parent, UNIFIED)
        for _, seed in PAIRS:
            protocols = []
            for mode in MODES:
                p = self.live.verify(mode, seed)
                self.assertEqual(p.pop("mode"), mode)
                self.assertEqual(p["seed"], seed)
                self.assertEqual(p["revision"], "N1-Maker")
                self.assertEqual((p["home"], p["model"]), (HOME, MODEL))
                self.assertEqual(p["budget"], dict(limit_ms=None, wall_s=None))
                for f in (source, *(UNIFIED / name for name in
                          ("live.py", "runtime.py", "perception.py", "offline.py", "env.sh")),
                          path("Maker").resolve(), Path("m4lite/checkpoints/best.pt").resolve()):
                    self.assertEqual(p["files"][str(f)], sha(f))
                protocols.append(p)
            self.assertEqual(*protocols)

    def test_no_credit_for_empty_claim(self):
        import offline
        scores = []
        for mode in MODES:
            with tempfile.TemporaryDirectory(dir=HERE) as tmp:
                p = Path(tmp)
                events = [dict(event="end", ms=0, reason="completion_claim"),
                          dict(event="closed", ms=0)]
                (p/"freeze.json").write_text(json.dumps(self.live.verify(mode, 0)))
                (p/"events.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
                (p/"states.bin").touch()
                (p/"seal.json").write_text(json.dumps({f.name:sha(f) for f in p.iterdir()}))
                with patch.object(mj, "mj_step", side_effect=AssertionError("no stepping")):
                    result = offline.audit(p)
                scores.append(result)
                self.assertTrue(result["unverified_claim"])
                self.assertFalse(result["physical"])
                checks = result["strict"]["checks"]
                for name in ("scraped", "removed", "drive", "link", "pin", "pad",
                             "touch_test", "module_test", "load_then_release",
                             *(f"screw_{i}" for i in range(6))):
                    self.assertFalse(checks[name])
                (p/"events.jsonl").write_text("")
                with self.assertRaises(ValueError):
                    offline.verify(p)
        self.assertEqual(*scores)

    def test_separate_drop_and_regrasp_scores(self):
        from offline import Segments
        segments = Segments()
        for t in range(1, 1701):
            local = t if t <= 700 else t-700
            held = local <= 650
            obj = np.array([40. if local >= 600 else 0., 0., 20. if local > 100 else 0.])
            segments.add(t, obj, obj, obj[2], held, held, held, t > 1350)
        first, second = segments.rows
        self.assertEqual(first["drop"], 651)
        self.assertIsNone(first["place"])
        self.assertIsNone(second["drop"])
        self.assertEqual(second["grip"], 800)
        self.assertEqual(second["place"], 1650)

    def test_false_submission_and_replan(self):
        for mode in MODES:
            with self.subTest(mode=mode):
                plant = self.live.Plant(self.model, Sink(), mode, self.live.verify(mode, 0))
                plant.d.sensordata[:12] = 4.
                hands = {s: plant.read(s) for s in plant.ids}
                obs = Observation(0, hands, {}, {"right": {}, "left": {}})
                plant.camera.latest = obs, np.zeros((3,240,320,3),np.uint8), np.ones((240,320),np.float32)
                brain = self.live.Brain(0)
                session = Session(plant, plant.rec, brain, commands=lambda: ("submit",))
                session.request(Request("submit", "release", ("scraper",)), "policy")
                with patch.object(plant, "advance", side_effect=AssertionError("no stepping")), \
                     patch.object(plant, "control", return_value=False):
                    session.tick()
                    self.assertIsInstance(session.move, Move)
                    session.tick()
                    self.assertEqual(session.last, "replan")
                    session.tick()
                    self.assertIsInstance(session.move, Move)
                self.assertEqual(session.seq, 2)
                self.assertIsNone(session.end)
                requests = [e for e in plant.rec.events if e["event"] == "request"]
                self.assertEqual({e["source"] for e in requests}, {"external", "policy"})
                self.assertTrue(all(e["result"] == "rejected" for e in requests))

    def test_full_sequence_with_recovery(self):
        from fixture import Bench
        required = {"scrape", "remove", "motor", "link", "pad", "bend", "touch",
                    "straighten", "f1", "f2", "thumb", "rest", "present", "load", "release",
                    *(f"{k}{i}" for k in ("seat", "tight") for i in range(6))}
        for (_, seed), mode in product(PAIRS, MODES):
            with self.subTest(mode=mode, seed=seed):
                plant = self.live.Plant(self.model, Sink(), mode, self.live.verify(mode, seed))
                bench = Bench(plant)
                brain = self.live.Brain(seed)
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
                    plant.validate_aux(action.goal.aux)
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
                        self.assertEqual(last, "lost_visual" if mode == "vision" else "lost_pressure")
                        self.assertEqual(set(brain.evidence), {"scrape", "remove"})
                else:
                    self.fail(f"did not reach confirmation, last decisions {log[-12:]}")
                self.assertEqual(log[0], ("scrape", "scan"))
                self.assertTrue(replanned and dropped)
                self.assertIn(("scrape", "detour"), log)
                self.assertIn(("remove", "put_down"), log)
                self.assertIn(("motor", "reopen"), log)
                order = [("remove", "put_down"), ("motor", "reopen"), ("motor", "place"),
                         ("link", "place"), ("pad", "place"),
                         ("bend", "bend"), ("touch", "touch"), ("straighten", "straighten"),
                         ("rest", "rest"), ("present", "place"), ("load", "load"),
                         ("release", "release")]
                indices = [log.index(entry) for entry in order]
                self.assertEqual(indices, sorted(indices))
                for i in range(6):
                    shoe = ("f1", "f2", "thumb")[i//2]
                    self.assertLess(log.index((shoe, "place")), log.index((f"seat{i}", "place")))
                    self.assertLess(log.index((f"seat{i}", "place")), log.index((f"tight{i}", "drive")))
                    self.assertLess(log.index((f"tight{i}", "drive")), log.index(("rest", "rest")))
                self.assertEqual(plant.steps, 0)
                self.assertEqual(log.count(("motor", "close")), 2,
                                 "one induced drop should need only one extra close")

    def trace(self, mode, loaded):
        plant = self.live.Plant(self.model, Sink(), mode, self.live.verify(mode, 0))
        imgs = np.zeros((3, 240, 320, 3), np.uint8)
        z = np.ones((240, 320), np.float32)
        history = []
        rows = []
        inputs = []
        def hook(model, args):
            inputs.append(args[1][0].numpy().copy())
        plant.net.m.register_forward_pre_hook(hook)
        for i in range(12):
            raw = plant.d.sensordata
            raw[:] = 0
            if loaded:
                # Include both pads and tips, unload, saturate and vary the root wrench.
                raw[12:] = 100 + i
                if 0 < i < 10:
                    raw[:6] = [i, 0, 24, 7, 18, 31]
                    raw[6:12] = [1, 4, 3, i, 2, 1]
            expected = np.clip(raw[:6] + raw[6:12], 0, 25) if mode == "fusion25" else np.zeros(6)
            history.append(expected)
            plant.last = -1
            plant.capture()
            ms, _, hands = plant.camera.inbox.q.get_nowait()
            obs = Observation(ms, hands, {}, {"right": {}, "left": {}})
            np.testing.assert_array_equal(np.r_[hands["right"].load, hands["left"].load], expected)
            plant.camera.latest = obs, imgs, z
            v = plant.residual()
            self.assertEqual(len(inputs), i + 1)
            np.testing.assert_array_equal(inputs[-1][:, 33:], ([history[0]] * 8 + history)[-9:])
            row = [inputs[-1].ravel(), v.copy()]
            for side in ("right", "left"):
                s = hands[side]
                self.assertTrue(plant.control(side, s.xyz, s.R, s.flex+.006, {}, v, True))
                row.append(plant.delta[plant.flex[side]].copy())
            rows.append(np.concatenate(row))
        self.assertEqual((plant.steps, plant.d.time), (0, 0))
        return np.asarray(rows)

    def test_touch_isolation_and_control(self):
        baseline = self.trace("vision", False)
        np.testing.assert_array_equal(self.trace("vision", True), baseline)
        np.testing.assert_array_equal(self.trace("fusion25", False), baseline)
        fusion = self.trace("fusion25", True)
        np.testing.assert_array_equal(fusion[0], baseline[0])
        for sl in (slice(-9,-6), slice(-6,-3), slice(-3,None)):
            self.assertTrue(np.any(fusion[1:10, sl] != baseline[1:10, sl]), sl)


if __name__ == "__main__":
    unittest.main()
