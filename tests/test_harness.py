"""Optional System 0 trainer tests with disposable synthetic weights only."""

import importlib.util
import tempfile
import unittest
import sys
from pathlib import Path

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "skills/manufactory-sim/scripts")
)


@unittest.skipUnless(importlib.util.find_spec("torch"), "optional CPU PyTorch")
class HarnessTest(unittest.TestCase):
    def test_finetuning_and_partition_guards(self):
        import harness as h

        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp) / "fixture"
            report = h.example(d)
            base = d / "base.pt"
            pack = d / "windows.npz"
            index = d / "episodes.json"
            self.assertEqual(h.sha(base), report["inputs"]["weights"])
            self.assertNotEqual(h.sha(base), report["candidate_sha256"])
            for role in ["history", "holdout"]:
                self.assertLess(report["results"][role]["delta_mae_mrad"], 0)
            _, y, *_ = h.dataset(pack, index)
            self.assertTrue((y[16:32, :3] == 99).all())
            self.assertTrue((y[32:48, :3] != 99).all())
            rows = h.read_json(index)
            for i, key, val in [
                (3, "origin", rows[0]["origin"]),
                (2, "approved", False),
                (0, "kind", "unsure"),
                (0, "n", 0),
            ]:
                bad = h.read_json(index)
                bad[i][key] = val
                h.write_json(d / "bad.json", bad)
                with self.assertRaises(ValueError):
                    h.dataset(pack, d / "bad.json")
            with self.assertRaises(FileExistsError):
                h.fit(base, pack, index, d / "trial")
            factory = d / "factory.py"
            factory.write_text("from harness import Mini as S0\n")
            r = h.fit(base, pack, index, d / "external", factory, epochs=1)
            self.assertEqual(r["inputs"]["factory"], h.sha(factory))
            self.assertEqual(r["inputs"]["weights"], h.sha(base))
