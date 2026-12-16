"""Match a local SDK checkout by content. Do not download or redistribute meshes."""

import argparse
from hashlib import file_digest
from pathlib import Path


def match(root):
    expected = set(Path(__file__).with_name("robot.sha256").read_text().splitlines())
    hits = set()
    for f in root.rglob("*.obj"):
        if not f.is_file() or f.is_symlink():
            continue
        with f.open("rb") as stream:
            h = file_digest(stream, "sha256").hexdigest()
        if h in expected:
            hits.add(h)
    return len(hits), len(expected)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    n, total = match(p.parse_args().root)
    print(f"{n}/{total} matching OBJ files")
    raise SystemExit(int(n != total or total != 1079))
