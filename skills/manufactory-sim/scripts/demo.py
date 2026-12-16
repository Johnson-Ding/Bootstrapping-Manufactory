"""Synthetic fixture only. Usage: python demo.py generate demo.json ; python demo.py score demo.json"""

import hashlib, json, sys
import numpy as np
from pathlib import Path
from grasp import stages


def create(path):
    rows = []
    for ms in range(1, 1201):
        h = [40 * int(ms >= 600), 0, 20 * int(ms >= 151)]
        obj = h.copy()
        if ms >= 800:
            obj[2] = 0
        rows.append([ms, obj, h, obj[2], ms < 800, ms < 800, ms < 800, ms >= 800])
    path.write_text(json.dumps(rows, separators=(",", ":")))
    path.with_suffix(".sha256").write_text(
        hashlib.sha256(path.read_bytes()).hexdigest()
    )


def score(path):
    if (
        hashlib.sha256(path.read_bytes()).hexdigest()
        != path.with_suffix(".sha256").read_text()
    ):
        raise ValueError("seal mismatch")
    return stages(
        (t, np.array(p), np.array(h), *v)
        for t, p, h, *v in json.loads(path.read_text())
    )


if __name__ == "__main__":
    cmd, path = sys.argv[1], Path(sys.argv[2])
    if cmd == "generate":
        create(path)
    elif cmd == "score":
        print(json.dumps(score(path), sort_keys=True))
    else:
        raise ValueError(cmd)
