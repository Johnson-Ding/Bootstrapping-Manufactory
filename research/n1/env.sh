#!/bin/sh
# Portable public checks. Run from a checkout with Python 3.12 and NumPy.
set -eu
cd "$(dirname "$0")/../.."
exec "${PYTHON:-python3}" -m unittest tests.test_n1 tests.test_search tests.test_retention tests.test_viewpoints tests.test_replan -v
