import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from research.n1_public.grip import command, run
from research.n1_public.judge import score
from research.n1_public.protocol import STEPS, TASK, plant


class Grip(unittest.TestCase):
    def test_joint_only(self):
        model, _ = plant()
        self.assertEqual(model.nu, 14)
        self.assertEqual(model.neq, 0)
        self.assertEqual(model.nmocap, 0)
        self.assertEqual(model.body("coupon").mass[0], 0.06)
        for i in (0, 550, 1150, 1800):
            q = command(i, "hold")
            self.assertEqual(q.shape, (14,))
            self.assertFalse(q[7:].any())
            if i <= 1150:
                np.testing.assert_equal(q, command(i, "release"))

    def test_physics_and_independent_judge(self):
        with tempfile.TemporaryDirectory() as root:
            for variant in ("hold", "release"):
                path = Path(root) / variant
                receipt = run(path, variant)
                self.assertEqual(
                    {p.name for p in path.iterdir()},
                    {"events.jsonl", "seal.json", "freeze.json"},
                )
                with patch(
                    "research.n1_public.grip.command",
                    side_effect=AssertionError("controller invoked by judge"),
                ):
                    r = score(path, receipt)
                self.assertEqual(r["task"], TASK)
                self.assertEqual(r["elapsed_ms"], STEPS)
                self.assertEqual(r["passed"], variant == "hold")
                self.assertIsNotNone(r["marks_ms"]["lift"])
                if variant == "hold":
                    self.assertGreaterEqual(r["final_hold_ms"], 500)
                    self.assertIsNone(r["marks_ms"]["loss"])
                else:
                    self.assertEqual(r["reason"], "lost_grip")
                    self.assertIsNotNone(r["marks_ms"]["loss"])
                with self.assertRaises(FileExistsError):
                    run(path, variant)

    def test_reject_modified_and_resealed_trajectory(self):
        with tempfile.TemporaryDirectory() as root:
            p = Path(root) / "x"
            pin = run(p, "hold")
            with self.assertRaisesRegex(ValueError, "wrong receipt"):
                score(p, "0" * 64)
            f = p / "events.jsonl"
            lines = f.read_text().splitlines()
            event = json.loads(lines[0])
            event["qpos"][-7] += 0.05
            lines[0] = json.dumps(event)
            f.write_text("\n".join(lines) + "\n")
            with self.assertRaisesRegex(ValueError, "changed evidence"):
                score(p, pin)
            s = p / "seal.json"
            seal = json.loads(s.read_bytes())
            seal[f.name] = hashlib.sha256(f.read_bytes()).hexdigest()
            s.write_text(json.dumps(seal))
            with self.assertRaisesRegex(ValueError, "trajectory mismatch"):
                score(p, hashlib.sha256(s.read_bytes()).hexdigest())
