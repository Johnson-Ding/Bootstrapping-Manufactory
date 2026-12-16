import tempfile
import unittest
from pathlib import Path

from research.hand.bench import run, score


class BenchTest(unittest.TestCase):
    def test_release_changes_result(self):
        with tempfile.TemporaryDirectory() as d:
            for early in (False, True):
                folder = Path(d) / str(early)
                trial = run(folder, early)
                self.assertEqual(score(folder, trial["receipt"]), trial)
                self.assertEqual(trial["passed"], not early)
                attempt = trial["attempts"][0]
                self.assertIsNotNone(attempt["lift"])
                self.assertEqual(attempt["drop"] is not None, early)
                self.assertEqual(attempt["place"] is None, early)
