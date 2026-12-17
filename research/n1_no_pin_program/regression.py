"""Run paired assertions, retention and camera checks against this isolated build."""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.append(str(ROOT.parent / "n1_paircheck"))

# Local copy changes only the two route expectations that require a pin.
import pair_route as test_pair

import test_retention
import test_replan
import test_search
import test_unified
import test_no_pin
import test_program
import test_service
import test_viewpoints

# The frozen pair suite derives these paths from its own file, including
# where to create temporary negative-control evidence. Redirect only in memory.
test_pair.UNIFIED = ROOT
import tempfile
test_pair.HERE = Path(tempfile.gettempdir())

if __name__ == "__main__":
    suite = unittest.TestSuite(
        unittest.defaultTestLoader.loadTestsFromModule(m)
        for m in (
            test_unified,
            test_pair,
            test_no_pin,
            test_program,
            test_service,
            test_search,
            test_retention,
            test_viewpoints,
            test_replan,
        )
    )
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    sys.exit(not result.wasSuccessful())
