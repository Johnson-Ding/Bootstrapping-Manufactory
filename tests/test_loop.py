"""Offline CLI tests. Decisions in these tests belong only to disposable fixtures."""

import csv
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from PIL import Image

SKILL = Path(__file__).resolve().parents[1] / "skills/manufactory-sim"
CLI = SKILL / "scripts/sim.py"


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")


class LoopTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.case = self.root / "私有 case"
        self.spec = self.case / "spec.json"

    def cli(self, cmd, *args, expected=0):
        result = subprocess.run(
            [sys.executable, str(CLI), cmd, str(self.case), *map(str, args)],
            text=True,
            capture_output=True,
            cwd=self.root,
            check=False,
            env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"},
        )
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
        return result.stdout + result.stderr

    def review(self, code=0):
        output = self.cli("review", expected=code)
        page = Path(output.splitlines()[0])
        self.assertTrue(page.is_file())
        return page.parent

    def test_review_and_trial(self):
        self.cli("example")
        self.cli("trial", expected=2)
        folder = self.review()
        self.assertFalse(read(folder / "audit.json")["errors"])
        self.assertEqual(len(list(folder.glob("view-*.png"))), 4)
        self.assertIn("pending", self.cli("status"))
        self.cli("trial", expected=2)
        self.assertFalse((self.case / "runs").exists())
        decision = self.root / "decision.json"
        write(decision, {"revision": folder.name, "action": "approved", "note": "test fixture"})
        self.cli("decide", "--file", decision)
        self.cli("trial","--report")
        path = next((self.case / "runs").glob("*/result.json"))
        result = read(path)
        self.assertTrue(result["passed"])
        self.assertEqual(result["revision"], folder.name)
        self.assertGreater(result["checks"][0]["low"], 0.925)
        for channel in result["checks"][1:4]:
            self.assertGreater(channel["low"], 0.1)
            self.assertGreaterEqual(channel["samples"], 500)
        with path.with_name("trace.csv").open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 1901)
        self.assertTrue(all(abs(float(r["time_s"]) - i / 1000) < 1e-8 for i, r in enumerate(rows)))
        self.assertLess(abs(float(rows[-1]["check_1"]) - 0.845), 0.002)
        self.cli("decide", "--changes", folder.name, "--note", "change height")
        self.assertIn("changes_requested", self.cli("status"))
        self.cli("trial", expected=2)
        data = read(self.spec)
        data["questions"].append("second version")
        write(self.spec, data)
        newer = self.review()
        self.assertNotEqual(folder.name, newer.name)
        self.assertTrue(folder.is_dir())
        self.cli("decide", "--file", decision, expected=2)
        self.cli("trial", expected=2)

    def test_changed_input_and_artifact(self):
        self.cli("example")
        rev = self.review()
        self.cli("decide", "--approve", rev.name)
        for name in ["brief.md", "scene.xml", "spec.json", "sources.json"]:
            path = self.case / name
            original = path.read_bytes()
            path.write_bytes(original + b" ")
            self.assertIn("needs_review", self.cli("status"))
            self.cli("trial", expected=2)
            path.write_bytes(original)
        (self.case / "assets/part.obj").write_text("# mesh")
        self.cli("trial", expected=2)
        (self.case / "assets/part.obj").unlink()
        (rev / "review.html").write_text("changed")
        self.assertIn("Changed review artifact", self.cli("trial", expected=2))

    def test_unstable_part_and_wrong_mount(self):
        self.cli("example")
        path = self.case / "scene.xml"
        tree = ET.parse(path)
        tree.find(".//body[@name='part']").set("pos", ".135 -.08 1.6")
        tree.write(path)
        spec = read(self.spec)
        spec["objects"][0]["fixed"] = False
        write(self.spec, spec)
        folder = self.review(code=2)
        self.assertGreaterEqual(len(read(folder / "audit.json")["errors"]), 2)
        self.assertIn("blocked", self.cli("status"))
        self.cli("decide", "--approve", folder.name, expected=2)
        self.cli("trial", expected=2)

    def test_miss_is_failure(self):
        self.cli("example")
        plan = read(self.spec)
        plan["trial"]["commands"].pop(0)
        write(self.spec, plan)
        folder = self.review()
        self.cli("decide", "--approve", folder.name)
        self.cli("trial","--report", expected=1)
        report = read(next((self.case / "runs").glob("*/result.json")))
        self.assertFalse(report["passed"])
        self.assertLess(report["checks"][0]["high"], 0.85)
        self.assertFalse(report["checks"][1]["passed"])

    def test_home_pose_and_invalid_controls(self):
        self.cli("example")
        path = self.case / "scene.xml"
        tree = ET.parse(path)
        home = ET.SubElement(tree.getroot(), "keyframe")
        # Start the spare printer hinge at 0.5 radians. Other positions match reset.
        ET.SubElement(home, "key", name="home", qpos="0.5 .135 -.08 .845 1 0 0 0 0 0 0 0")
        tree.write(path)
        folder = self.review()
        self.cli("decide", "--approve", folder.name)
        self.cli("trial")
        self.assertFalse(list((self.case/"runs").glob("*/result.json")))
        with next((self.case / "runs").glob("*/trace.csv")).open() as f:
            row = next(csv.DictReader(f))
        self.assertAlmostEqual(float(row["qpos_0"]), 0.5)
        spec = read(self.spec)
        spec["trial"]["commands"][0]["ctrl"]["grip_a"] = 1
        write(self.spec, spec)
        self.assertIn("Bad control", self.cli("review", expected=2))
        self.cli("trial", expected=2)

    def test_input_errors(self):
        self.cli("example")
        self.cli("example", expected=2)
        original = read(self.spec)
        plan = read(self.spec)
        plan["views"][0]["camera"] = "missing"
        write(self.spec, plan)
        self.assertIn("Unknown model element", self.cli("review", expected=2))
        original["objects"][0]["refs"] = ["S01-99"]
        write(self.spec, original)
        self.assertIn("Unknown evidence", self.cli("review", expected=2))
        original["objects"][0]["refs"] = ["brief"]
        write(self.spec, original)
        (self.case / "scene.xml").write_text(
            '<mujoco><asset><mesh file="../other.stl"/></asset></mujoco>'
        )
        self.assertIn("relative file", self.cli("review", expected=2))

    @unittest.skipUnless(
        shutil.which("ffmpeg") and shutil.which("ffprobe"), "Install FFmpeg for video tests"
    )
    def test_multimedia_and_safe_review(self):
        path = self.root / "sample.mp4"
        subprocess.run(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-f",
                "lavfi",
                "-i",
                "testsrc2=size=240x160:duration=1:rate=20",
                "-c:v",
                "mpeg4",
                str(path),
            ],
            check=True,
        )
        image = self.root / "图 注.png"
        Image.new("RGB", (320, 160), "#139a8c").save(image)
        brief = "把料盘移到左边 </script><script>window.alert(1)</script>"
        self.cli("init", "--brief", brief, "--media", path, image, "--samples", 2, "--at", 0.5)
        records = read(self.case / "sources.json")
        self.assertEqual([f["at_s"] for f in records[0]["frames"]], [0.25, 0.5, 0.75])
        self.assertEqual(records[1]["frames"][0]["id"], "S02-01")
        self.assertTrue((self.case / "sheet-01.jpg").exists())
        self.assertFalse((self.case / "scene.xml").exists())
        sample = SKILL / "examples/workcell"
        shutil.copyfile(sample / "scene.xml", self.case / "scene.xml")
        spec = read(sample / "spec.json")
        spec["objects"][0]["refs"] = ["S01-02", "S02-01"]
        write(self.spec, spec)
        content = (self.review() / "review.html").read_text(encoding="utf-8")
        self.assertNotIn(brief, content)
        data = json.loads(
            re.search(
                r'<script id="data" type="application/json">(.*?)</script>', content, re.DOTALL
            )[1]
        )
        self.assertEqual(data["brief"], brief)
        self.assertTrue(
            data["sources"][0]["frames"][0]["src"].startswith("data:image/jpeg;base64,")
        )
        self.assertTrue(all(v["src"].startswith("data:image/png;base64,") for v in data["views"]))


if __name__ == "__main__":
    unittest.main()
