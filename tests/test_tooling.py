import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "skills/manufactory-sim/scripts"))
import tooling

REGISTER = {
    "sop": [
        {"name": "clip", "source": "sheet 3 D7"},
        {"name": "caliper", "source": "sheet 9 D7", "not_used": "replaced by nothing, station not simulated"},
    ],
    "used": [
        {"name": "part", "role": "product", "bodies": ["E"]},
        {"name": "clip", "role": "sop", "sop": "clip", "bodies": ["CLIP"]},
    ],
}


class ToolingTest(unittest.TestCase):
    def test_clean_register_passes(self):
        r = tooling.audit(REGISTER, ["E", "CLIP"])
        self.assertTrue(r["ok"], r["errors"])
        self.assertEqual(r["not_in_sop"], [])

    def test_undeclared_body_and_hidden_force_are_refused(self):
        with self.assertRaisesRegex(ValueError, "SLIDER"):
            tooling.require(REGISTER, ["E", "CLIP", "SLIDER"])
        with self.assertRaisesRegex(ValueError, "side spring"):
            tooling.require(REGISTER, ["E", "CLIP"], ["side spring"])

    def test_aid_needs_evidence_and_is_listed_separately(self):
        reg = copy.deepcopy(REGISTER)
        aid = {"name": "lid", "role": "aid", "bodies": ["LID"], "replaces": "clip"}
        reg["used"].append(aid)
        self.assertEqual(len(tooling.audit(reg, ["LID"])["errors"]), 3)
        aid.update(why="w", sop_way="s", tried="not tested")
        r = tooling.require(reg, ["LID"])
        self.assertEqual([x["name"] for x in r["not_in_sop"]], ["lid"])
        self.assertEqual(r["sop_replaced"], ["clip"])

    def test_false_sop_claim_change_and_unused_item(self):
        reg = copy.deepcopy(REGISTER)
        reg["used"][1].update(sop="spring lid")
        self.assertIn("not in the SOP list", " ".join(tooling.audit(reg)["errors"]))
        reg = copy.deepcopy(REGISTER)
        reg["used"][1]["role"] = "sop_modified"
        self.assertIn("changed", " ".join(tooling.audit(reg)["errors"]))
        reg = copy.deepcopy(REGISTER)
        del reg["sop"][1]["not_used"]
        self.assertFalse(tooling.audit(reg)["ok"])
        self.assertFalse(tooling.audit({"used": []})["ok"])


if __name__ == "__main__":
    unittest.main()
