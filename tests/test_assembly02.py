import json
import unittest

import assembly02 as audit


class InspectionTest(unittest.TestCase):
    def setUp(self):
        self.data = json.loads(audit.INPUT.read_bytes())

    def score(self):
        return audit.evaluate(json.dumps(self.data).encode())

    def test_summary(self):
        result = audit.verify()
        self.assertEqual((result["receipts"], result["interfaces_passed"]), (2, 1))
        self.assertEqual((result["neutral_fit_count"], result["required_relative_parts"]), (0, 23))
        self.assertEqual(result["geometry"], "incomplete")

    def test_limits_and_receipts(self):
        for part in self.data["parts"].values():
            part.update(max_mm=2, max_deg=3)
        for item in self.data["interfaces"].values():
            item.update(max_mm=2, max_deg=3)
        result = self.score()
        self.assertEqual(result["interfaces_passed"], 2)
        self.assertEqual(result["input"], "modified input")
        self.assertEqual(result["geometry"], "geometry only")
        self.assertEqual(result["functional_acceptance"], "unverified")
        part.update(max_mm=2.001)
        self.assertEqual(self.score()["neutral_fit_count"], 22)

    def test_invalid(self):
        for key, value in [("max_mm", True), ("max_mm", float("nan")), ("max_deg", -1),
                           ("max_deg", 181), ("receipt", 1)]:
            self.setUp()
            next(iter(self.data["interfaces"].values()))[key] = value
            with self.assertRaises(ValueError):
                self.score()
        self.setUp()
        self.data["parts"].popitem()
        with self.assertRaises(ValueError):
            self.score()
        with self.assertRaises(ValueError):
            audit.evaluate(b'{"run":1,"run":2}')
