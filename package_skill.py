"""Build a deterministic skill bundle from the distribution tree."""

from pathlib import Path
import runpy
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED


def package(root):
    base = root / "skills"
    out = root / "downloads" / "manufactory-sim.zip"
    out.parent.mkdir(exist_ok=True)
    files = []
    for p in sorted((base / "manufactory-sim").rglob("*")):
        if ".ruff_cache" in p.parts or "__pycache__" in p.parts or p.name == ".DS_Store":
            continue
        if p.is_symlink():
            raise ValueError(p)
        if not p.is_file():
            continue
        if p.name != "LICENSE" and p.suffix not in {
            ".txt",
            ".md",
            ".py",
            ".html",
            ".json",
            ".xml",
            ".yaml",
        }:
            raise ValueError(p)
        files.append(p)
    manifest = runpy.run_path(str(base / "manufactory-sim/scripts/studio.py"))["FILES"]
    if [p.relative_to(base / "manufactory-sim").as_posix() for p in files] != manifest:
        raise ValueError("Review distribution files against the standalone Studio manifest")
    with ZipFile(out, "w") as z:
        for p in files:
            z.writestr(
                ZipInfo(p.relative_to(base).as_posix()),
                p.read_bytes(),
                compress_type=ZIP_DEFLATED,
            )
    with ZipFile(out) as z:
        if z.testzip() or any(
            z.read(n) != (base / n).read_bytes() for n in z.namelist()
        ):
            raise ValueError("Archive mismatch")
    print(len(files), out)


if __name__ == "__main__":
    package(Path(__file__).resolve().parent)
