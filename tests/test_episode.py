from pathlib import Path
import json, sys, tempfile, unittest, threading, time

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "skills/manufactory-sim/scripts")
)
import episode as ep


class Tests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root = Path(d.name)

    def test_fixture(self):
        for variant in ("place", "drop", "push", "assembly_error", "violation"):
            folder = self.root / variant
            pin = ep.fixture(folder, variant)
            result = ep.score(folder, pin)
            self.assertEqual(result, ep.score(folder, pin))
            self.assertEqual(result["passed"], variant == "place")
            self.assertEqual(
                set(p.name for p in folder.iterdir()),
                {"seal.json", "events.jsonl", "freeze.json"},
            )
            if variant == "place":
                self.assertEqual(
                    result["attempts"][0],
                    dict(
                        contact=1,
                        grip=100,
                        lift=151,
                        hold=650,
                        carry=650,
                        place=1099,
                        drop=None,
                    ),
                )
            if variant == "push":
                self.assertIsNone(result["attempts"][0]["lift"])
            if variant == "drop":
                self.assertEqual(result["attempts"][0]["drop"], 740)
            if variant == "assembly_error":
                self.assertEqual(
                    result["first_error"],
                    dict(ms=300, observed="lock", expected="seat"),
                )
            if variant == "violation":
                self.assertTrue(result["violations"])
                self.assertEqual(result["attempts"][0]["place"], 1099)

    def test_seals(self):
        f = self.root / "test"
        with self.assertRaises(ValueError):
            ep.score(f, "")
        pin = ep.fixture(f)
        with self.assertRaises(ValueError):
            ep.score(f, "0" * 64)
        for name in ("events.jsonl", "freeze.json", "seal.json"):
            p = f / name
            old = p.read_bytes()
            p.write_bytes(old + b" ")
            with self.assertRaises(ValueError):
                ep.score(f, pin)
            p.write_bytes(old)

    def test_freeze(self):
        a = [{"version": 1} for _ in range(3)]
        pins = {ep.freeze(*a)}
        for x in a:
            x["version"] = 2
            pins.add(ep.freeze(*a))
            x["version"] = 1
        self.assertEqual(len(pins), 4)

    def test_policy(self):
        for vision in (True, False):
            seen = []
            calls = []
            recovered = []
            ready = threading.Event()
            proceed = threading.Event()

            class Port:
                t = 0

                def observe(self):
                    return dict(rgb=[0], touch=[1], truth=40, grade=False)

                def signal(self):
                    return "lost" if self.t == 720 else None

                def recover(self, s):
                    recovered.append((self.t, s))

                def valid(self, target):
                    return target in ("one", "two")

                def servo(self, target):
                    calls.append((self.t, target))

                def advance(self):
                    self.t += 1
                    if self.t == 1:
                        ready.wait(2)
                    if self.t == 610:
                        proceed.set()
                    time.sleep(0.0001)

                def evidence(self):
                    return dict(
                        row=[[0] * 3, [0] * 3, 0, False, False, False, True],
                        violations=[],
                    )

                def termination(self):
                    return ("user_abort", "operator") if self.t == 1000 else None

            def actor(obs):
                seen.append(obs)
                if obs["ms"] == 0:
                    ready.set()
                if obs["ms"] == 200:
                    proceed.wait(2)
                return dict(
                    target="one" if not obs["ms"] else "two",
                    timeout_ms=900 if obs["ms"] < 800 else 55,
                )

            f = self.root / str(vision)
            snap = ep.freeze({"id": 1}, {"id": 2}, {"id": 3}, vision_only=vision)
            pin = ep.execute(f, snap, Port(), actor)
            self.assertTrue(
                all(
                    set(x) == ({"rgb", "ms"} if vision else {"rgb", "ms", "touch"})
                    for x in seen
                )
            )
            self.assertTrue(
                any(200 < t < 610 and target == "one" for t, target in calls)
            )
            self.assertTrue(
                any(610 <= t < 720 and target == "two" for t, target in calls)
            )
            self.assertIn((720, "lost"), recovered)
            self.assertTrue(any(t > 800 for t, _ in recovered))
            self.assertEqual(
                [e["ms"] for e in ep.verified(f, pin)[1] if e["event"] == "check"],
                [0, 200, 400, 600, 800],
            )
            self.assertEqual(ep.score(f, pin)["termination"], "user_abort")

    def test_regrasp(self):
        f = self.root / "drop"
        pin = ep.fixture(f, "drop")
        out = self.root / "continued"
        rec = ep.Recorder(out, (f / "freeze.json").read_bytes())
        for e in ep.verified(f, pin)[1][:740]:
            rec.note(**e)
        g = self.root / "ok"
        for e in ep.verified(g, ep.fixture(g))[1][:-1]:
            e["ms"] += 740
            rec.note(**e)
        result = ep.score(out, rec.close(1940, "completed", "placed"))
        self.assertTrue(result["passed"])
        self.assertEqual(result["attempts"][0]["drop"], 740)
        self.assertEqual(result["attempts"][1]["place"], 1839)

    def test_no_media(self):
        import subprocess

        cli = Path(ep.__file__).with_name("sim.py")
        subprocess.run(
            [sys.executable, str(cli), "line", "demo", str(self.root / "demo")],
            check=True,
            capture_output=True,
        )
        self.assertFalse(
            [
                p
                for p in self.root.rglob("*")
                if p.suffix in {".mp4", ".html", ".png", ".jpg"}
                or p.name in {"result.json", "score.json"}
            ]
        )

    def test_termination(self):
        for kind in ("completed", "unable", "infrastructure", "user_abort"):

            class Port:
                def termination(self):
                    return kind, "explicit reason"

            f = self.root / kind
            pin = ep.execute(
                f, ep.freeze({"id": 1}, {"id": 2}, {"id": 3}), Port(), lambda _: None
            )
            result = ep.score(f, pin)
            self.assertEqual(result["termination"], kind)
            self.assertFalse(result["passed"])

    def test_negative(self):
        import numpy as np
        from grasp import stages

        for key in ("push", "pivot", "self", "bump", "wrong", "supported"):

            def samples():
                for t in range(1, 1201):
                    h = np.array([40 if t >= 600 else 0, 0, 20 if t >= 151 else 0])
                    obj = h.copy()
                    if key == "push":
                        obj[2] = 0
                    held = key not in ("self", "wrong") and (key != "bump" or t < 10)
                    yield (
                        t,
                        obj,
                        h,
                        0 if key == "pivot" else obj[2],
                        held,
                        held,
                        key != "pivot",
                        key == "supported",
                    )

            self.assertIsNone(stages(samples())["lift"])
