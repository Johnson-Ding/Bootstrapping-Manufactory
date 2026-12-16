import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from research.n1 import offline


class Evidence(unittest.TestCase):
    def test_tamper_and_incomplete(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            (d / "freeze.json").write_text(
                json.dumps(dict(version="3.1", revision="N1-Maker"))
            )
            (d / "states.bin").write_bytes(b"")

            def seal(events):
                (d / "events.jsonl").write_text(
                    "".join(json.dumps(dict(event=k)) + "\n" for k in events)
                )
                data = {
                    p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                    for p in d.iterdir()
                    if p.name != "seal.json"
                }
                raw = json.dumps(data).encode()
                (d / "seal.json").write_bytes(raw)
                return hashlib.sha256(raw).hexdigest()

            with self.assertRaises(ValueError):
                offline.verify(d, seal(["end"]))
            pin = seal(["end", "closed"])
            offline.verify(d, pin)
            with self.assertRaises(ValueError):
                offline.verify(d, "0" * 64)
            (d / "states.bin").write_bytes(b"x")
            with self.assertRaises(ValueError):
                offline.verify(d, pin)

    def test_door_receipts(self):
        self.assertIn("opened", offline.required_for("N1-Maker"))
        self.assertIn("closed", offline.required_for("N1-Maker"))

    @unittest.skipUnless(importlib.util.find_spec("torch"), "training extra")
    def test_weight_and_sensor_modes(self):
        from research.n1.inference import Residual, trim

        prev = np.full(3, 0.05)
        z = np.zeros(3)
        args = (np.full(3, 0.12), prev, z, z)
        np.testing.assert_allclose(
            trim(*args, balanced=True, flex=z), [0.044, 0.044, 0.056]
        )
        np.testing.assert_allclose(
            trim(*args, balanced=True, side="left", flex=z), trim(*args)
        )
        with self.assertRaises(ValueError):
            trim(*args, balanced=True)
        rgb = np.zeros((3, 240, 320, 3), np.uint8)
        depth = np.ones((240, 320))
        q = np.zeros(33)
        models = [Residual(k) for k in ("vision", "fusion25")]
        self.assertEqual(sum(p.numel() for p in models[0].net.parameters()), 309634)
        outputs = []
        for m in models:
            v = m.predict(rgb, depth, q, np.full(24, 30.0))
            outputs.append(v)
            self.assertEqual(v.shape, (3,))
        self.assertFalse(np.array_equal(*outputs))
        self.assertFalse(models[0].history[0][33:].any())
        np.testing.assert_array_equal(models[1].history[0][33:], np.full(6, 25))
        with self.assertRaises(ValueError):
            models[1].predict(rgb, depth, q)
        self.assertTrue(
            (trim(np.ones(3), np.zeros(3), np.ones(3) * 10, np.zeros(3)) < 0).all()
        )


@unittest.skipUnless(importlib.util.find_spec("torch"), "training extra")
class Training(unittest.TestCase):
    def test_synthetic_pack_and_split(self):
        from research.n1.train import train

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            data = root / "inputs.npz"
            y = np.zeros((8, 7), np.float32)
            y[:, 4::2] = 1
            pack = dict(
                x=np.zeros((8, 9, 39), np.float32),
                y=y,
                view=np.zeros((8, 10, 48, 64), np.uint8),
                val=np.arange(8) % 2,
                idx=np.arange(8),
            )
            np.savez(data, **pack)
            self.assertTrue(np.isfinite(train(data, root / "out", epochs=3)))
            self.assertTrue((root / "out/best.npz").is_file())
            pack["idx"][1] = 0
            np.savez(data, **pack)
            with self.assertRaisesRegex(ValueError, "overlapping"):
                train(data, root / "bad")
