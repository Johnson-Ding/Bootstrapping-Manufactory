"""Offline v3.1 measurements and synthetic interventions. No v3.2 rollout."""

import json
import unittest
from dataclasses import replace

import numpy as np
from goal_harness import System0, rotation

import offline
import test_search
from brain import Brain
from handle import Search
from live import ROOT, Camera, Plant, load, mj, verify
from test_search import MODES, render
from test_unified import Sink

PAIR = ROOT.parent / "n1_paircheck" / "runs_v31" / "pair01"


class Replay(unittest.TestCase):
    static_view = test_search.SealedViews.static_view

    @classmethod
    def setUpClass(cls):
        m = cls.m = load()
        cls.camera = Camera(m)
        cls.camera.start()
        cls.addClassCleanup(cls.camera.join)
        cls.addClassCleanup(cls.camera.inbox.offer, None)
        cls.data = {}
        for mode in MODES:
            folder = PAIR / mode
            proto, log = offline.verify(folder)
            assert (proto["mode"], proto["seed"], proto["version"]) == (mode, 0, "3.1")
            events = list(map(json.loads, (folder / "events.jsonl").read_text().splitlines()))
            boundaries = {e["ms"]: e for e in events if e["event"] == "observe"}
            times = set(boundaries) | {e["image"] for e in events if e["event"] == "check"}
            q = np.memmap(folder / "states.bin", "<f8", "r", shape=(log[-1]["ms"], m.nq + m.nu))
            plant = Plant(m, None, mode, verify(mode, 0))
            frames = {}
            # Replay only the old controls. The plant is never passed to Brain.
            for t, row in enumerate(q, 1):
                plant.d.ctrl[:] = row[m.nq :]
                mj.mj_step(m, plant.d)
                assert np.array_equal(plant.d.qpos, row[: m.nq])
                if t not in times or (t > 7600 and t not in boundaries):
                    continue
                hands = {s: plant.read(s) for s in plant.ids}
                if mode == "vision":
                    assert not any(s.load.any() for s in hands.values())
                o = frames[t] = render(cls.camera, t, row[: m.nq], hands)
                if t in boundaries:
                    assert o.digest == boundaries[t]["observation"]["digest"]
                    for side, h in hands.items():
                        np.testing.assert_allclose(
                            h.load, boundaries[t]["observation"]["hands"][side]["load"]
                        )
            decisions = [e for e in log if e["event"] == "decision"]
            scans = [e["ms"] for e in decisions if e["phase"] == "scan" and e["ms"] > 7600]
            cls.data[mode] = frames, q, scans

    def closed(self, mode):
        frames, _, _ = self.data[mode]
        b = Brain()
        for t, o in frames.items():
            if t <= 1318:
                b.search.add(o)
        b.pick = b.search.position.copy()
        b.move(frames[5036], "close", grip=0.135)
        action = b.decide(frames[5036], "achieved")
        self.assertEqual(action.phase, "settle", (mode, b.guard.signal, b.guard.base))
        return b, action

    def test_old_pivot_is_not_clearance(self):
        for mode, (frames, q, _) in self.data.items():
            b, a = self.closed(mode)
            self.assertAlmostEqual(a.goal.xyz[0] - b.anchor[0], 0)
            self.assertLess(a.goal.xyz[2] - b.anchor[2], 10)
            self.assertGreater((rotation(a.goal.rot) @ np.array([1.0, 0.0, 0.0]))[2], 0.69)
            plant = Plant(self.m, None, mode, verify(mode, 0))
            self.static_view(plant, q[5035, : self.m.nq], a.goal, 5200)
            warnings = []
            for t, o in frames.items():
                if 5036 < t <= 7600:
                    signal = b.monitor(o, a)
                    if signal:
                        warnings.append((t, signal))
                    self.assertFalse(b.guard.clear(t))
            print(mode, "recorded path optical warnings", warnings[:4])
            self.assertTrue(any(t <= 5800 and why == "sliding" for t, why in warnings))
            self.assertGreater(frames[7600].palms["right"]["scraper"], 2000)
            # Feed the old boundary that formerly commanded an immediate reopen.
            boundary = next(t for t in frames if t > 7600)
            action = b.decide(
                frames[boundary], "lost_visual" if mode == "vision" else "lost_pressure"
            )
            self.assertEqual(action.phase, "review")
            self.assertGreater(min(action.goal.grip), 0)
            self.assertFalse(b.evidence)

    def test_relocalize_and_approach(self):
        for mode, (frames, q, scans) in self.data.items():
            b, a = self.closed(mode)
            b.monitor(frames[7600], a)
            hint = b.guard.hint.copy()
            first, second = scans[:2]
            b.recover(frames[7600], "lost_visual")
            b.phase = "retreat"
            a = b.decide(frames[first], "achieved")
            self.assertEqual(a.phase, "scan")
            a = b.decide(frames[second], "achieved")
            self.assertEqual(a.phase, "align")
            plant = Plant(self.m, None, mode, verify(mode, 0))
            state = q[second - 1, : self.m.nq]
            o, pose = self.static_view(plant, state, a.goal, second + 1200)
            a = b.decide(o, "achieved")
            self.assertEqual(a.phase, "approach")
            o, _ = self.static_view(plant, pose, a.goal, second + 2500)
            self.assertEqual(b.decide(o, "achieved").phase, "close")
            self.assertFalse(b.evidence)
            # Evaluate only after all decisions. Neither object nor contact
            # truth is included in any observation.
            d = mj.MjData(self.m)
            d.qpos[:] = state
            mj.mj_forward(self.m, d)
            err = np.linalg.norm(d.geom("grip").xpos * 1000 - b.pick)
            angle = np.degrees(
                np.arccos(
                    np.clip(d.geom("grip").xmat.reshape(3, 3)[:, 0] @ b.search.axes[0], -1, 1)
                )
            )
            print(mode, "reacquisition mm, deg", err, angle)
            self.assertLess(err, 5)
            self.assertLess(angle, 6)
            for altered in (
                replace(frames[first], ms=second),
                replace(frames[second], search=replace(frames[second].search, palms={})),
                replace(
                    frames[second],
                    search=replace(frames[second].search, orange=frames[second].search.orange[:8]),
                ),
                replace(frames[second], ms=first + 2600),
            ):
                search = Search(hint)
                self.assertIsNone(search.add(frames[first]))
                self.assertIsNone(search.add(altered))

    def test_reference_sweep_and_closure(self):
        # Nominal rigid design relative to the observed grip. This checks
        # direction and clearance of the command, not dynamic attachment.
        corners = np.array([[x, y, z] for x in (275, 281) for y in (-21, 21) for z in (-83, -67)])
        for mode, (frames, q, _) in self.data.items():
            b, a = self.closed(mode)
            s = frames[5036].hands["right"]
            plant = Plant(self.m, Sink(), mode, verify(mode, 0))
            plant.d.qpos[:] = q[5035, : self.m.nq]
            plant.d.ctrl[:] = q[5035, self.m.nq :]
            mj.mj_forward(self.m, plant.d)
            plant.d.sensordata[:] = 0
            plant.history = np.zeros((9, 6))
            b.monitor(replace(frames[5036], ms=5236), a)
            a = b.decide(replace(frames[5036], ms=5436), "achieved")
            self.assertEqual(a.phase, "unhook")
            self.assertTrue(3 <= a.goal.xyz[0] - b.anchor[0] <= 5)
            servo = System0(a.goal, s)
            start = s.xyz.copy()
            local = (corners + b.pick - start) @ s.R
            for tick in range(80):
                x, r, f = servo.servo(s, np.zeros(3))
                if tick == 0:
                    self.assertTrue(plant.control("right", x, r, f, {}, np.zeros(3), True))
                    self.assertTrue(np.all(plant.delta[plant.flex["right"]] >= 0))
                shift = local @ r.T + x - b.pick - corners
                self.assertGreaterEqual(shift[:, 0].min(), -0.01)
                self.assertGreaterEqual(shift[:, 2].min(), -0.01)
                s = replace(s, xyz=x, R=r)
            self.assertGreater(shift[:, 0].min(), 3)
            self.assertGreater(shift[:, 2].min(), 5)
            print(mode, "nominal lip sweep minimum endpoint gain mm", shift.min(0).round(2))
            self.assertEqual(plant.steps, 0)

    def test_new_scan_uses_last_sighting(self):
        for mode, (frames, q, scans) in self.data.items():
            b, a = self.closed(mode)
            b.monitor(frames[7600], a)
            b.recover(frames[7600], "lost_visual")
            b.phase = "retreat"
            first = scans[0]
            pose = q[first - 1, : self.m.nq]
            plant = Plant(self.m, None, mode, verify(mode, 0))
            o = frames[first]
            for i in range(7):
                a = b.decide(o, "achieved")
                if a.phase != "scan":
                    break
                plant.validate_aux(a.goal.aux)
                o, pose = self.static_view(plant, pose, a.goal, o.ms + 750)
            self.assertEqual(a.phase, "align")
            print(mode, "new static scan count", i)
            self.assertLess(i, 6)

    def test_interrupted_extraction_cannot_skip_to_carry(self):
        for mode, (frames, _, _) in self.data.items():
            o = frames[5036]
            b, _ = self.closed(mode)
            a = b.decide(replace(o, ms=o.ms + 200), "replan")
            self.assertEqual(a.phase, "review")
            b.monitor(replace(o, ms=o.ms + 400), a)
            a = b.decide(replace(o, ms=o.ms + 800), "achieved")
            self.assertEqual(a.phase, "reseat")
            self.assertFalse(b.evidence)
            self.assertGreater(min(a.goal.grip), 0)

    def test_short_gap_vs_loss(self):
        for mode, (frames, _, _) in self.data.items():
            o = frames[5036]
            for symptom in ("obscured", "pressure_gap", "sliding", "empty"):
                if mode == "vision" and symptom == "pressure_gap":
                    continue
                b, a = self.closed(mode)
                s = o.hands["right"]
                flex = np.full(3, 0.13) if symptom == "empty" else s.flex.copy()
                if symptom == "sliding":
                    flex[2] -= 0.11
                gap = replace(
                    o,
                    ms=o.ms + 200,
                    hands={
                        "right": replace(
                            s,
                            flex=flex,
                            load=np.zeros(3) if symptom in ("pressure_gap", "empty") else s.load,
                        )
                    },
                )
                if symptom in ("obscured", "empty"):
                    gap = replace(gap, palms={"right": {}})
                signal = b.monitor(gap, a)
                self.assertEqual(
                    signal,
                    ("lost_pressure" if mode == "fusion25" else "lost_visual")
                    if symptom == "empty"
                    else symptom,
                )
                self.assertEqual(b.monitor(gap, a), signal)
                self.assertEqual(b.guard.count, 1)
                review = b.decide(gap, signal)
                self.assertEqual(review.phase, "review")
                self.assertGreater(min(review.goal.grip), 0)
                keep = gap if symptom in ("sliding", "empty") else o
                b.monitor(replace(keep, ms=gap.ms + 200), review)
                action = b.decide(replace(keep, ms=gap.ms + 540), "achieved")
                if symptom == "empty":
                    self.assertEqual(action.phase, "reopen")
                    self.assertIsNotNone(b.search.hint)
                elif symptom == "sliding":
                    self.assertEqual(action.phase, "reseat")
                    self.assertGreater(min(action.goal.grip), 0)
                    self.assertEqual(
                        b.decide(replace(gap, ms=gap.ms + 940), "achieved").phase, "reopen"
                    )
                else:
                    self.assertEqual(action.phase, "settle")
                self.assertFalse(b.evidence)

    def test_balanced_grip_isolation(self):
        for mode, (frames, q, _) in self.data.items():
            plant = Plant(self.m, Sink(), mode, verify(mode, 0))
            plant.balanced = True
            plant.d.qpos[:] = q[5035, : self.m.nq]
            mj.mj_forward(self.m, plant.d)
            s = plant.read("right")
            plant.d.ctrl[plant.flex["right"]] = s.flex
            plant.history = np.zeros((9, 6))
            outputs = []
            for raw in (0.0, 12.0):
                plant.d.sensordata[:] = raw
                self.assertTrue(
                    plant.control("right", s.xyz, s.R, s.flex + 0.006, {}, np.zeros(3), True)
                )
                outputs.append(plant.delta[plant.flex["right"]].copy())
            self.assertEqual(np.array_equal(*outputs), mode == "vision")
            self.assertEqual(plant.steps, 0)

    def test_recheck_before_feeding(self):
        for mode, (frames, _, _) in self.data.items():
            b, a = self.closed(mode)
            frame = frames[5036]
            self.assertEqual(a.phase, "settle")
            # A stale or prematurely completed dwell cannot authorize feed.
            b.monitor(frame, a)
            self.assertEqual(
                b.decide(replace(frame, ms=frame.ms + 150), "achieved").phase, "review"
            )
            self.assertFalse(b.evidence)

    def test_synthetic_clearance(self):
        for mode, (frames, _, _) in self.data.items():
            o = frames[5036]
            for dz in (0, 55, None):
                b, a = self.closed(mode)
                s = o.hands["right"]
                obs = replace(
                    o,
                    ms=o.ms + 300,
                    hands={"right": replace(s, xyz=s.xyz + [15, 0, 55])},
                    search=replace(
                        o.search, blade=None if dz is None else o.search.blade + [15, 0, dz]
                    ),
                )
                b.monitor(obs, a)
                b.monitor(replace(obs, ms=obs.ms + 600), a)
                self.assertEqual(b.guard.clear(obs.ms + 600), dz == 55)
                self.assertFalse(b.evidence)


if __name__ == "__main__":
    unittest.main()
