"""Contract, concurrency, isolation and short development runs. No formal execution."""

import ast
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import pad_fixture
from goal_harness import Sample
from harness import Session, Tape, execute, frozen
from policy import World, validate
from refine import Guard, Limits, Refine
from score import score
from servo import Abort
from station import Plant, home, mj, pressure
from supervisor import OPS, Bus


def step(op="look", args=None, k="self", s="right"):
    return dict(hand=s, target=k, op=op, args=[-0.42, 0.95] if args is None else args)


def plan(*steps):
    return dict(why="test", decision="replace", steps=list(steps))


def simulated(prompt, schema, notify, cancel):
    notify("cli_written")
    notify("turn_started")
    return dict(output=plan(step(), step(args=[-0.2, 0.95])), source="test_double")


class Unit(unittest.TestCase):
    def test_thresholds(self):
        L = Limits()
        self.assertEqual(
            (L.contact, L.opposed, L.relieve, L.stop), (0.30, 0.36, 12.0, 15.0)
        )
        with self.assertRaises(ValueError):
            Limits(4)
        for f, n in [(12.0, 50), (12.01, 9), (14.99, 9)]:
            g = Guard()
            self.assertFalse(any(g.tick([f, 0, 0], False) for i in range(n)))
            self.assertIsNone(g.tick([0.01, 0, 0], False))
        for f, n in [(12.01, 10), (15.0, 1), (25.0, 1)]:
            g = Guard()
            self.assertEqual(
                [g.tick([0, 0, f], True) for i in range(n)],
                [None] * (n - 1) + ["overload"],
            )
        dummy = SimpleNamespace(sensordata=np.arange(24) * 3.0)
        np.testing.assert_equal(pressure("fusion25", dummy), [18, 24, 25, 25, 25, 25])
        np.testing.assert_equal(pressure("vision", object()), np.zeros(6))

    def test_contact_boundaries_and_continuous_trim(self):
        for f, accepted in [(0.12, False), (0.3, False), (0.301, True)]:
            self.assertEqual(f > Limits().contact, accepted)
        for f, accepted in [(0.3, False), (0.36, False), (0.36001, True)]:
            self.assertEqual(f > Limits().opposed, accepted)
        h = Sample(np.zeros(3), np.eye(3), np.zeros(3), np.array([0.15, 0.0, 0.0]))
        z = np.zeros(3)
        for enabled in (False, True):
            local = Refine(enabled)
            local.update("grip", h, z, z, z, 0, True, z)
            self.assertEqual(bool(np.linalg.norm(local.bias)), enabled)
        local = Refine(True)
        self.assertIsNone(local.update("insert", h, z, z, z, 7, False, z))
        self.assertEqual(local.update("insert", h, z, z, z, 7, False, z), "inspect")

    def test_slip_loss_reobserve_and_continue(self):
        g = Guard()
        for _ in range(100):
            self.assertIsNone(g.tick([1.0, 0.0, 1.0], True))
        for _ in range(39):
            self.assertIsNone(g.tick([0.6, 0.0, 0.0], True))
        self.assertEqual(g.tick([0.6, 0.0, 0.0], True), "slip")
        self.assertEqual([g.tick([0.0, 0.0, 0.0], True) for i in range(18)][-1], "lost")
        w = World("fusion25")
        w.failure("lost_right", {"right": "pin"})
        with self.assertRaises(Abort):
            w.check(step("carry", [1, 2, 3, 9, 9, 9]))
        a = step("grip", [0.12], "pin")
        with self.assertRaises(Abort):
            w.check(a)
        for x in [step("open", []), step(), a]:
            w.check(x)
            w.completed(x, {})
        self.assertEqual(w.recovered, 1)
        w.check(step("carry", [0, 0, 15, 9, 9, 9]))
        self.assertFalse(w.ready())

    def test_limits_and_goal_coverage(self):
        for op, n in OPS.items():
            v = [0] * n
            if op in ("drive", "wait"):
                v[-1] = 100
            validate(step(op, v, "thumb-"))
        for a in [
            step("wait", [-1]),
            step("move", [9] * 5),
            step("drive", [13, 200], "f1+"),
            step(args=[np.nan, 0]),
            step("grip", [0.4]),
            step("other", []),
        ]:
            with self.assertRaises(Abort):
                validate(a)
        w = World("vision")
        with self.assertRaises(Abort):
            w.check(step("install", []))
        for k in ("motor", "link", "pin"):
            w.completed(step("insert", [0] * 6), {"right": k})
        w.check(step("install", []))
        for op, v in [
            ("blade", [0] * 6),
            ("install", []),
            ("bend", [0.2]),
            ("probe", [0, 0, 1]),
            ("bend", [0]),
            ("rest", []),
            ("load", [0.1] * 4),
            ("release", []),
        ]:
            w.completed(step(op, v), {})
        with self.assertRaises(Abort):
            w.check(step("install", []))
        for site in ("f1", "thumb", "f2"):
            for sign in "+-":
                w.completed(step("insert", [0] * 6, site + sign), {})
                w.completed(step("drive", [10, 2200], site + sign), {})
        self.assertTrue(w.ready())

    def test_slow_out_of_order_and_priority(self):
        gate = threading.Event()
        log = []

        def slow(prompt, schema, notify, cancel):
            if "hold_this" in prompt:
                gate.wait(2)
            return dict(output=plan(step()))

        b = Bus(lambda name, **kw: log.append((name, kw)), slow)
        b.send(0, {"hold_this": 1}, "grid")
        b.send(200, {}, "grid")
        b.send(400, {}, "grid")
        self.assertEqual(b.poll(400, 1)[0], 2)
        gate.set()
        self.assertIsNone(b.poll(400, 1))
        b.send(400, {}, "grid")
        self.assertIsNone(b.poll(1700, 1))
        gate.clear()
        b.send(1800, {"hold_this": 1}, "grid")
        b.send(2000, {"hold_this": 1}, "grid")
        b.invalidate()
        b.send(2011, {}, "urgent")
        self.assertEqual(b.poll(2011, 1)[2], "urgent")
        gate.set()
        b.close(2011)
        self.assertEqual(sum(k == "unsent" for k, d in log), 1)
        self.assertIn("stale", [d.get("reason") for k, d in log])

    def test_execution_has_no_judge_imports(self):
        for f in Path(".").glob("*.py"):
            if f.stem in ("score", "regression", "bench", "bh03_open_exam"):
                continue
            for node in ast.walk(ast.parse(f.read_text())):
                if isinstance(node, (ast.Import, ast.ImportFrom)):
                    self.assertFalse(
                        set(ast.unparse(node).replace(".", " ").split())
                        & {"score", "bh03_open_exam", "bench"}
                    )


class Physics(unittest.TestCase):
    def test_pad_transaction_and_function_limits(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "p.npz"
            m, x = home()
            self.assertFalse(pad_fixture.record(m, x, path)["manual_score"])
            with self.assertRaises(AssertionError):
                pad_fixture.apply(m, x)
            j = m.actuator("product_f2_flex").id
            readings = []
            for angle in (0.18, 0.0):
                x.ctrl[j] = angle
                mj.mj_step(m, x, nstep=500)
                readings.append(float(x.joint("product_f2_flex").qpos[0]))
            print("isolated bend/return rad", readings, "no pin or touch credit")
            self.assertGreater(readings[0], 0.12)
            self.assertLess(abs(readings[1]), 0.03)
            n, y = home()
            with np.load(path) as z:
                pad_fixture.replay(n, y, z)
            self.assertTrue(y.eq_active[n.equality("fasten_pad").id])

    def test_movement_replacement_and_unreachable(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Plant("vision")
            t = Tape(Path(folder), p)
            s = Session(p, t, simulated)
            try:
                s.capture()
                p.d.sensordata[:] = 50
                s.apply((1, plan(step(), step("open", [])), "plan"))
                for _ in range(23):
                    s.control()
                old = s.servo.active
                replacement = step(args=[0.45, 0.96])
                s.apply((2, plan(replacement), "grid"))
                s.control()
                self.assertNotEqual(old, s.servo.active)
                self.assertEqual(s.servo.active, replacement)
                self.assertFalse(s.steps)
                self.assertFalse(s.servo.net.state[:, 33:].any())
                s.apply((3, plan(step("move", [820, 0, 0, 9, 9, 9])), "grid"))
                with self.assertRaisesRegex(Abort, "unreachable"):
                    s.control()
                s.fault("unreachable", {})
                self.assertFalse(s.servo.active)
                self.assertEqual(s.bus.poll(p.ms, 1)[2], "urgent")
                with self.assertRaises(Abort):
                    s.apply((5, dict(decision="finish", steps=[]), "plan"))
            finally:
                s.bus.close(p.ms)
                p.renderer.close()
                t.f.close()
                t.rows.close()

    def test_sealed_entry_and_pure_vision(self):
        for mode in ("vision", "fusion25"):
            with tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp) / "check"
                execute(root, mode, 401, simulated)
                data = score(root)
                self.assertTrue(data["replay_exact"])
                self.assertFalse(data["passed"])
                self.assertEqual(data["counts"]["grid"], 3)
                self.assertEqual(data["counts"].get("astra_decisions", 0), 0)
                with self.assertRaises(FileExistsError):
                    execute(root, mode, 1, simulated)
                with (root / "controls.gz").open("ab") as f:
                    f.write(b"bad")
                with self.assertRaises(ValueError):
                    score(root)


if __name__ == "__main__":
    print("freeze", frozen())
    unittest.main(verbosity=2)
