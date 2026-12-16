"""Run a local fixture, then check it in another interpreter."""

import argparse
import json
from pathlib import Path
import subprocess
import sys


def main():
    p = argparse.ArgumentParser()
    subs = p.add_subparsers(dest="action", required=True)
    for k in ("demo", "run", "score"):
        cmd = subs.add_parser(k)
        cmd.add_argument("folder", type=Path)
        if k == "run":
            cmd.add_argument("--variant", required=True, choices=["hold", "release"])
        if k == "score":
            cmd.add_argument("--receipt", required=True)
    a = p.parse_args()
    if a.action == "score":
        from .judge import score

        result = score(a.folder, a.receipt)
    elif a.action == "run":
        from .grip import run

        result = dict(receipt=run(a.folder, a.variant))
    else:
        from .grip import run

        a.folder.mkdir(parents=True, exist_ok=False)
        rows = []
        for key in ("hold", "release"):
            folder = a.folder / key
            pin = run(folder, key)
            raw = subprocess.check_output(
                [
                    sys.executable,
                    "-m",
                    "research.n1_public.task",
                    "score",
                    str(folder),
                    "--receipt",
                    pin,
                ],
                text=True,
            )
            rows.append(dict(variant=key, **json.loads(raw)))
        result = dict(
            rounds=len(rows), successes=sum(r["passed"] for r in rows), results=rows
        )
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
