"""Local evidence collection. Describing the scene is the multimodal agent's job."""

from __future__ import annotations

import hashlib
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageOps

ROOT = Path(__file__).resolve().parents[1]


def sha(path: Path) -> str:
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def write_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
    )


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def tool(cmd, *args):
    if not shutil.which(cmd):
        raise ValueError(f"Video input needs {cmd} on PATH")
    result = subprocess.run(
        [cmd, "-v", "error", *args], capture_output=True, timeout=90, check=False
    )
    if result.returncode:
        raise ValueError(result.stderr.decode(errors="replace")[-600:] or f"{cmd} failed")
    return result.stdout


def frame_times(path, samples, at):
    meta = json.loads(
        tool(
            "ffprobe",
            "-protocol_whitelist",
            "file",
            "-select_streams",
            "v:0",
            "-show_entries",
            "format=duration:stream=duration",
            "-of",
            "json",
            str(path),
        )
    )
    if not meta.get("streams"):
        raise ValueError("No video stream")
    source = meta["streams"][0]
    duration = float(source.get("duration") or meta.get("format", {}).get("duration", 0))
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError("Video needs a positive duration")
    if any(not 0 <= t < duration for t in at):
        raise ValueError(f"Requested time outside video [0, {duration})")
    times = {round(duration * (i + 0.5) / samples, 6) for i in range(samples)}
    return duration, sorted(times.union(at))


def thumbnail(path, dst):
    with Image.open(path) as im:
        im = ImageOps.exif_transpose(im).convert("RGB")
        im.thumbnail((1200, 900), Image.Resampling.LANCZOS)
        im.save(dst, "JPEG", quality=91, exif=b"")


def collect(folder, files, samples, at):
    if not 1 <= samples <= 32 or len(at) > 32:
        raise ValueError("Use 1–32 samples and at most 32 extra times")
    media = folder / "media"
    media.mkdir()
    records = []
    for i, src in enumerate(files, 1):
        src = src.resolve(strict=True)
        key = f"S{i:02d}"
        item = {"id": key, "name": src.name, "sha256": sha(src), "frames": []}
        records.append(item)
        if src.suffix.lower() in {".mp4", ".mov", ".m4v", ".mkv", ".webm", ".avi"}:
            item["kind"] = "video"
            item["duration_s"], times = frame_times(src, samples, at)
        else:
            item["kind"], times = "image", [None]
        for j, t in enumerate(times, 1):
            fid = f"{key}-{j:02d}"
            jpg = media / f"{fid}.jpg"
            if t is None:
                thumbnail(src, jpg)
            else:
                tmp = media / "decoded.png"
                tool(
                    "ffmpeg",
                    "-nostdin",
                    "-protocol_whitelist",
                    "file",
                    "-ss",
                    str(t),
                    "-i",
                    str(src),
                    "-map",
                    "0:v:0",
                    "-frames:v",
                    "1",
                    "-vf",
                    "scale=1200:900:force_original_aspect_ratio=decrease",
                    "-y",
                    str(tmp),
                )
                if not tmp.is_file():
                    raise ValueError(f"No frame at {t}s, choose a slightly earlier time")
                thumbnail(tmp, jpg)
                tmp.unlink()
            item["frames"].append({"id": fid, "at_s": t, "file": f"media/{jpg.name}"})
    return records


def sheet(folder, records):
    frames = [f for src in records for f in src["frames"]]
    for page, start in enumerate(range(0, len(frames), 12), 1):
        chunk = frames[start : start + 12]
        canvas = Image.new("RGB", (1080, math.ceil(len(chunk) / 3) * 241), "#101d27")
        for i, f in enumerate(chunk):
            x, y = (i % 3) * 360, (i // 3) * 241
            with Image.open(folder / f["file"]) as im:
                canvas.paste(ImageOps.pad(im, (350, 202), color="#182936"), (x + 5, y + 5))
            stamp = "" if f["at_s"] is None else f"   {f['at_s']:.3f} s"
            ImageDraw.Draw(canvas).text((x + 9, y + 214), f["id"] + stamp, fill="#c3eddd")
        canvas.save(folder / f"sheet-{page:02d}.jpg", quality=93)


def prepare(args):
    case = args.case.resolve()
    if case.exists():
        raise ValueError("Choose a new case directory to preserve existing work")
    case.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=case.parent) as tmp:
        folder = Path(tmp) / "input"
        folder.mkdir()
        (folder / "assets").mkdir()
        if args.cmd == "example":
            for name in ("scene.xml", "spec.json", "brief.md"):
                shutil.copyfile(ROOT / "examples/workcell" / name, folder / name)
            records = []
        else:
            brief = (
                args.brief
                if args.brief is not None
                else args.brief_file.read_text(encoding="utf-8")
            )
            if not brief.strip():
                raise ValueError("Supply a task brief")
            (folder / "brief.md").write_text(brief, encoding="utf-8")
            records = collect(folder, args.media, args.samples, args.at)
            sheet(folder, records)
            write_json(
                folder / "spec.json",
                {
                    "title": "",
                    "goal": "",
                    "objects": [],
                    "assumptions": [],
                    "questions": [],
                    "acceptance": [],
                    "views": [],
                },
            )
        write_json(folder / "sources.json", records)
        folder.rename(case)
    print(f"Prepared {case} • {sum(len(s['frames']) for s in records)} reference frames")
