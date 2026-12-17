"""Resolve the two pre-existing Git blobs read-only. Expand only on the external disk."""

import hashlib
import os
import subprocess
import zipfile
from pathlib import Path

OUT = Path(os.environ["OUT"])
REF = "5394724faba8c505ed2d67b242d0fb2aa73e95df"


def fetch(n, h):
    p = OUT / n
    if not p.exists():
        b = subprocess.check_output(
            [
                "git",
                "-C",
                os.environ["SRC"],
                "show",
                REF + ":experiments/n1_supervision/" + n,
            ]
        )
        assert hashlib.sha256(b).hexdigest() == h
        p.write_bytes(b)
    assert hashlib.sha256(p.read_bytes()).hexdigest() == h
    return p


def prepare():
    fetch("best.pt", "1274235136de3e4398cc9ec118feb78aa34513d95ca8c6aa40db934bd004895f")
    z = fetch(
        "N1.zip", "386f0eec9bba174ad14e485531e72fe1feccfa7abd64c65059b74b0d1f77eb4c"
    )
    with zipfile.ZipFile(z) as src:
        for n in src.namelist():
            dest = OUT / "base" / n
            if not dest.exists():
                src.extract(n, OUT / "base")
            assert dest.read_bytes() == src.read(n)


if __name__ == "__main__":
    prepare()
