"""A simulated user decision is restricted to isolated test folders."""

import sys, json, tempfile, unittest, subprocess
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / "skills/manufactory-sim"
sys.path.insert(0, str(SKILL / "scripts"))
import sim, line, judge, line_model, inspection
from intake import read_json, write_json, sha
import server


class LineTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.case = Path(tmp.name) / "bench"

    def approve(self, rev):
        sim.decide(
            self.case,
            SimpleNamespace(file=None, approve=rev, note="isolated regression fixture"),
        )

    def test_reuse_and_replay(self):
        r = line.build(self.case, line.preset("none", "none"))
        self.assertEqual(
            read_json(self.case / "reviews" / r / "audit.json")["actuators"], 0
        )
        history = []
        for device, task in [("axis", "pass"), ("axis", "miss"), ("gauge", "pass")]:
            recipe = line.preset(device, task)
            rev = line.build(self.case, recipe)
            with self.assertRaises(ValueError):
                line.execute(self.case, rev)
            self.approve(rev)
            rid = line.execute(self.case, rev)
            history.append((rid, task))
            self.assertFalse((self.case / "runs" / rid / "score.json").exists())
        for rid, task in history:
            self.assertEqual(judge.judge(self.case, rid)[0]["passed"], task == "pass")

    def test_bad_evidence(self):
        rev = line.build(self.case, line.preset("axis", "miss"))
        self.approve(rev)
        rid = line.execute(self.case, rev)
        folder = self.case / "runs" / rid
        write_json(folder / "score.json", {"passed": True})
        self.assertFalse(judge.judge(self.case, rid)[0]["passed"])
        seal = read_json(folder / "seal.json")
        rows = read_json(folder / "trace.json")
        for a in [
            rows[:-1],
            [dict(rows[0], tick=1)] + rows[1:],
            [dict(rows[0], encoder_mm=999)] + rows[1:],
        ]:
            write_json(folder / "trace.json", a)
            seal["trace.json"] = sha(folder / "trace.json")
            write_json(folder / "seal.json", seal)
            with self.assertRaises(ValueError):
                judge.judge(self.case, rid)
        write_json(folder / "trace.json", rows)
        seal["trace.json"] = sha(folder / "trace.json")
        seal["revision"] = "0" * 16
        write_json(folder / "seal.json", seal)
        with self.assertRaises((ValueError, OSError)):
            judge.judge(self.case, rid)
        (folder / "trace.json").unlink()
        seal["revision"] = rev
        write_json(folder / "seal.json", seal)
        with self.assertRaises((ValueError, OSError)):
            judge.judge(self.case, rid)

    def test_configuration(self):
        for group, key, value in [
            ("device", "sensor", "bad"),
            ("device", "joint", "bad"),
            ("device", "interface", "unknown"),
            ("task", "object", "bench"),
            ("task", "budget_ms", 10),
            ("device", "stroke_mm", 200),
        ]:
            recipe = line.preset("axis", "pass")
            recipe[group][key] = value
            with self.assertRaises(ValueError):
                line_model.compile_line(**recipe)
        with self.assertRaises(ValueError):
            line_model.compile_line(**line.preset("none", "pass"))
        for key in ["target_mm", "duration_ms", "hold_ms", "tolerance_mm"]:
            recipe = line.preset("axis", "pass")
            recipe["task"]["steps"][0][key] = -1
            with self.assertRaises(ValueError):
                line_model.compile_line(**recipe)

    def test_media_scale_and_mcp(self):
        root = self.case.parent
        image = root / "cell.png"
        Image.new("RGB", (320, 240), "orange").save(image)
        key = "0" * 16
        subprocess.run(
            [
                sys.executable,
                str(SKILL / "scripts/sim.py"),
                "init",
                str(root / key),
                "--brief",
                "Example",
                "--media",
                str(image),
            ],
            check=True,
        )
        layout = line.preset("axis", "pass")["layout"]
        layout["fixtures"][0]["refs"] = ["S01-01"]
        with patch.object(server, "ROOT", root):
            result = server.indexing_world("axis", "pass", layout=layout, video_id=key)
            self.case = server.case(result["world_id"])
            self.assertEqual(result["state"], "pending")
            with self.assertRaises(ValueError):
                server.indexing_run(result["world_id"], result["revision"])
            self.approve(result["revision"])
            r = server.indexing_run(result["world_id"], result["revision"])
            self.assertTrue(
                server.indexing_score(result["world_id"], r["run_id"])["passed"]
            )

    def test_offline_case(self):
        import assembly02

        self.assertEqual(assembly02.verify(), inspection.verify())
        for name in ["measurements.json", "expected.json"]:
            self.assertEqual(
                (assembly02.CASE / name).read_bytes(),
                (inspection.CASE / name).read_bytes(),
            )
