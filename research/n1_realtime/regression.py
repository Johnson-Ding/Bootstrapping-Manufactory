"""Independently exercise the contact predicate, online gate, Home and evidence seals."""

import unittest

import numpy as np

from goal_harness import rotation
from scene import mj, model, start
from snaps import MATES, Mechanism, Pair, qualify

I = np.eye(3)


def paired(fault=None, swap=False):
    p = Pair()
    for t in range(410):
        x = np.array([0.0, 0.0, 10.0 * max(0.0, 1 - t / 350)])
        b = np.zeros(3)
        force = [1.0, 1.0, 1.0, 1.0]
        R = I
        if fault == "single":
            force[0] = 0.0
        if fault == "late" and t < 350:
            force[1] = 0.0
        if fault == "sequential":
            force[int(t >= 200) * 2] = 0.0
        if fault == "tap" and t != 409:
            force[0] = 0.0
        if fault == "gap" and t == 257:
            force[2] = 0.0
        if fault == "weak":
            force[0] = 0.11
        if fault == "moved":
            b[1] = 0.025 * t
        if fault == "side":
            x[1] = 2.1
        if fault == "tilt":
            R = rotation([0.056, 0, 0])
        if fault == "carry":
            x[2] = 0.0
        if fault == "before_seat" and t > 350:
            force[0] = 0.0
        result = p.sample(
            t,
            ["left" if swap else "right", "BH_palm"],
            ["right" if swap else "left", "printed_link"],
            x,
            R,
            b,
            I,
            force,
        )
    return result


class Rules(unittest.TestCase):
    def test_thresholds(self):
        from limits import CONTACT, OPPOSED, RELIEVE, STOP

        self.assertEqual((CONTACT, OPPOSED, RELIEVE, STOP), (0.30, 0.36, 12.0, 15.0))

    def test_busy_epoch(self):
        import threading
        import time
        from supervisor import Bus

        events = []
        release = threading.Event()

        def hold(*args):
            release.wait(1)
            return dict(output=dict(decision="stop"))

        bus = Bus(lambda k, **v: events.append((k, v)), hold)
        for t in range(200, 1201, 200):
            bus.send(t, dict(active="test"), "grid")
            bus.dispatch(t, "test", True)
        self.assertEqual(len(bus.live), 1)
        self.assertEqual(bus.pending[1], 1200)
        self.assertEqual(sum(k == "unsent" for k, _ in events), 4)
        bus.send(1200, {}, "renew")
        self.assertEqual(len(bus.live), 2)
        bus.invalidate()
        release.set()
        until = time.monotonic() + 1
        while bus.live and time.monotonic() < until:
            self.assertFalse(list(bus.poll(1200)))
            time.sleep(0.001)
        bus.close(1200)
        self.assertEqual(
            sum(k == "discard" and v["reason"] == "superseded" for k, v in events), 2
        )

    def test_both(self):
        for swap in (True, False):
            proof = paired(swap=swap)
            self.assertGreaterEqual(proof["stroke_mm"], 8)
            self.assertEqual(proof["end"], 409)

    def test_false_positives(self):
        for fault in "single late sequential tap gap weak moved side tilt carry before_seat".split():
            with self.subTest(fault=fault):
                self.assertIsNone(paired(fault))

    def test_seat(self):
        q = (np.zeros(3), I, 0.12)
        self.assertTrue(qualify([q] * 40))
        self.assertFalse(qualify([q] * 39))
        for bad in [
            (np.ones(3) * 1.5, I, 0.12),
            (q[0], I, 0.02),
            (q[0], rotation([0, 0.065, 0]), 0.12),
            (np.array([0.6, 0, 0]), I, 0.12),
        ]:
            self.assertFalse(qualify([bad] + [q] * 39))

    def test_home(self):
        m = model()
        d = start(m)
        self.assertEqual(m.neq, 6)
        self.assertEqual(m.body("gate").jntnum[0], 0)
        for n in MATES:
            self.assertFalse(d.eq_active[m.equality("fasten_" + n).id])
        for n in (
            "BH_palm",
            "BH_f1",
            "BH_f2",
            "BH_thumb",
            "printed_link",
            "scraper",
            "test30",
        ):
            self.assertEqual(m.jnt_type[m.body(n).jntadr[0]], mj.mjtJoint.mjJNT_FREE)
        mj.mj_step(m, d, nstep=500)
        self.assertFalse(d.warning.number.any())
        self.assertLess(np.max(abs(d.qpos - m.key_qpos[0])), 0.001)
        self.assertLess(m.geom("blade").size[0] + d.geom("blade").xpos[0], 0.71)

    def test_joint_freedom(self):
        m = model()
        d = start(m)
        d.ctrl[32:36] = 0.09
        mj.mj_step(m, d, nstep=400)
        self.assertTrue(np.all(d.qpos[m.jnt_qposadr[m.actuator_trnid[32:, 0]]] > 0.065))

    def test_commit_at_actual_pose(self):
        m = model()
        d = start(m)
        a = Mechanism(m)
        # An isolated, displaced synthetic gate input, never an episode.
        j = m.body("printed_link").jntadr[0]
        q = m.jnt_qposadr[j]
        d.qpos[q : q + 3] = d.body("product_f2").xpos + [0.0007, 0.0, 0.0]
        mj.mj_forward(m, d)
        before = d.qpos.copy(), d.qvel.copy()
        for t in range(40):
            from collections import defaultdict

            a.tick(d, t, defaultdict(float, {("product_f2", "printed_link"): 0.2}))
        self.assertIn("link", a.lock)
        self.assertAlmostEqual(m.equality("fasten_link").data[3], 0.0007, places=8)
        self.assertTrue(
            np.array_equal(before[0], d.qpos) and np.array_equal(before[1], d.qvel)
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
