import json
import importlib
import tempfile
import unittest
from pathlib import Path

skill = Path(__file__).resolve().parents[1] / "skills/manufactory-sim"
api = vars(importlib.import_module("skills.manufactory-sim.scripts.discovery"))
review, confirm = api["review"], api["confirm"]


class DiscoveryTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.source = Path(tmp.name)
        self.brief = json.loads((skill / "references/multi-sku.json").read_text())

    def test_open_questions(self):
        r = review(self.brief, self.source)
        with self.assertRaises(ValueError):
            confirm(r, r["revision"], "confirm", "ok")

    def test_revision_and_decision(self):
        self.brief["questions"] = []
        r = review(self.brief, self.source)
        rev = r["revision"]
        for decision, reply in [("revise", "change"), ("confirm", " ")]:
            with self.assertRaises(ValueError):
                confirm(r, rev, decision, reply)
        self.assertEqual(confirm(r, rev, "confirm", "scope only")["status"], "scope_confirmed")
        changed = review(dict(self.brief, motion="Two simultaneous holds"), self.source)
        (self.source / "brief.md").write_text("new input")
        for other in (changed, review(self.brief, self.source)):
            with self.assertRaises(ValueError):
                confirm(other, rev, "confirm", "old scope")

    def test_missing_evidence(self):
        with self.assertRaises(ValueError):
            review(dict(self.brief, evidence=" "), self.source)

    def test_profiles(self):
        for task, access, candidate in [
            ("planar", "fixed", "SCARA"), ("spatial", "fixed", "six-axis"),
            ("conveyor", "fixed", "Delta"), ("long_bed", "fixed", "gantry"),
            ("pallet", "fixed", "Palletizing"), ("transport", "floor", "AMR"),
            ("mobile_pick", "floor", "Mobile manipulator"),
            ("inspection", "floor", "Wheeled"), ("inspection", "stairs", "Legged")
        ]:
            with self.subTest(task=task, access=access):
                self.brief["profile"].update(task=task, access=access)
                fit = review(self.brief, self.source)["fit"]
                self.assertIn(candidate, fit["candidate"])
                self.assertFalse(fit["questions"])

    def test_sku_count_does_not_imply_two_arms(self):
        self.brief["questions"] = []
        self.brief["profile"].update(change="process", people="shared")
        first = review(self.brief, self.source)
        self.assertEqual(first["fit"]["candidate"], "SCARA")
        self.assertIn("collaborative", str(first["fit"]["checks"]))
        self.brief["profile"]["support"] = "simultaneous"
        second = review(self.brief, self.source)
        self.assertIn("dual-arm", second["fit"]["candidate"])
        with self.assertRaises(ValueError):
            confirm(second, first["revision"], "confirm", "yes")

    def test_unknown_or_blocked_route(self):
        self.brief["questions"] = []
        for task, access in [("unknown", "unknown"), ("mobile_pick", "stairs"),
                             ("transport", "fixed"), ("spatial", "floor")]:
            self.brief["profile"].update(task=task, access=access)
            r = review(self.brief, self.source)
            self.assertIsNone(r["fit"]["candidate"])
            self.assertEqual(r["status"], "needs_answers")
            with self.assertRaises(ValueError):
                confirm(r, r["revision"], "confirm", "yes")

    def test_invalid_profile(self):
        self.brief["profile"]["change"] = "automatic"
        with self.assertRaises(ValueError):
            review(self.brief, self.source)
