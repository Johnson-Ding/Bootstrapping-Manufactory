"""Package only the public training entry points, independently of Studio.html."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

here = Path(__file__).resolve().parent
root = here.parents[1]
skill = root / "skills/manufactory-sim"
files = {
    "SKILL.md": (here / "SKILL.md").read_bytes(),
    "LICENSE": (skill / "LICENSE").read_bytes(),
    "system0.md": (skill / "references/system0.md").read_bytes(),
    "scripts/package.json": b'{"type":"module","private":true}\n',
    "sample.json": b'{"mass":360,"mu":32,"offset":0,"limit":19,"force":15}\n',
}
for file in ("cli.js","engine.js"):
    files["scripts/"+file] = (here.parent/file).read_bytes()
for file in ("harness.py","intake.py","requirements.txt"):
    files["scripts/"+file] = (skill/"scripts"/file).read_bytes()
with ZipFile(root/"downloads/manufactory-training.zip","w") as z:
    for name, data in sorted(files.items()):
        z.writestr(ZipInfo("manufactory-training/"+name),data,compress_type=ZIP_DEFLATED)
