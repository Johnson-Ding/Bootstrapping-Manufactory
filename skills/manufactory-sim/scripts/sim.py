"""Create, inspect, revise and test a local MuJoCo workcell."""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from datetime import UTC, datetime
from pathlib import Path

import mujoco as mj
from intake import ROOT, prepare, read_json, sha, write_json
from physics import audit, capture, load_case, require, reset, trial

INPUTS = ("brief.md", "scene.xml", "spec.json", "sources.json")


def fingerprints(case):
    paths = [case / name for name in INPUTS]
    for group in ("assets", "media"):
        folder = case / group
        require(not folder.is_symlink(), f"Unsupported symlink {folder}")
        for file in folder.rglob("*"):
            require(not file.is_symlink(), f"Unsupported symlink {file}")
            if file.is_file():
                paths.append(file)
    for file in paths:
        require(
            file.is_file() and not file.is_symlink(),
            f"Missing input or symlink at {file}",
        )
    return {f.relative_to(case).as_posix(): sha(f) for f in sorted(paths)}


def revision(case):
    files = fingerprints(case)
    engine = {
        "mujoco": mj.__version__,
        "audit": sha(ROOT / "scripts/physics.py"),
        "template": sha(ROOT / "assets/review.html"),
        "runner": sha(Path(__file__)),
    }
    if "line" in read_json(case / "spec.json"):
        engine.update(
            {
                n: sha(ROOT / "scripts" / n)
                for n in ("line_model.py", "line.py", "judge.py")
            }
        )
    digest = hashlib.sha256(
        json.dumps([files, engine], sort_keys=True).encode()
    ).hexdigest()
    return digest[:16], files


def inline_image(path):
    mime = "png" if path.suffix.lower() == ".png" else "jpeg"
    return f"data:image/{mime};base64," + base64.b64encode(path.read_bytes()).decode(
        "ascii"
    )


def html(case, out, rev, spec, sources, report, views):
    for view in views:
        view["src"] = inline_image(out / view["image"])
    for src in sources:
        for frame in src["frames"]:
            frame["src"] = inline_image(case / frame["file"])
    data = {
        "rev": rev,
        "spec": spec,
        "sources": sources,
        "audit": report,
        "views": views,
        "brief": (case / "brief.md").read_text(encoding="utf-8"),
    }
    template = (ROOT / "assets/review.html").read_text(encoding="utf-8")
    encoded = json.dumps(data, ensure_ascii=False, allow_nan=False).replace(
        "<", r"\u003c"
    )
    (out / "review.html").write_text(
        template.replace("__REVIEW_DATA__", encoded), encoding="utf-8"
    )


def review(case, *, fixture_only=False):
    rev, files = revision(case)
    path = case / "reviews" / rev
    path.parent.mkdir(exist_ok=True)
    if not path.exists():
        spec, sources, model = load_case(case)
        report = audit(model, spec)
        with tempfile.TemporaryDirectory(dir=path.parent) as temp:
            out = Path(temp) / "review"
            out.mkdir()
            if fixture_only:
                from line import fixture

                require(
                    fixture(case),
                    "Headless snapshots are restricted to built-in fixtures",
                )
            else:
                views = capture(model, spec, out)
            write_json(out / "audit.json", report)
            if not fixture_only:
                html(case, out, rev, spec, sources, report, views)
            for name in INPUTS:
                shutil.copyfile(case / name, out / name)
            if "line" in spec and (case / "media").is_dir():
                shutil.copytree(case / "media", out / "media")
            if (case / "assets").exists():
                shutil.copytree(case / "assets", out / "assets")
            require(
                fingerprints(case) == files,
                "Inputs changed during build. Run review again.",
            )
            snapshot = {
                p.relative_to(out).as_posix(): sha(p)
                for p in out.rglob("*")
                if p.is_file()
            }
            write_json(
                out / "manifest.json",
                {"revision": rev, "inputs": files, "snapshot": snapshot},
            )
            out.rename(path)
    if not fixture_only:
        print(path / "review.html")
    _, state = status(case)
    if state == "blocked":
        for msg in read_json(path / "audit.json")["errors"]:
            print(msg, file=sys.stderr)
        return 2
    return 0


def status(case):
    rev, files = revision(case)
    path = case / "reviews" / rev
    state = "needs_review"
    if path.exists():
        manifest = read_json(path / "manifest.json")
        require(
            manifest["inputs"] == files and manifest["revision"] == rev,
            "Review mismatch",
        )
        for name, digest in manifest["snapshot"].items():
            file = (path / name).resolve()
            require(
                file.is_relative_to(path.resolve()) and sha(file) == digest,
                f"Changed review artifact {name}. Archive the broken review folder and rebuild.",
            )
        report = read_json(path / "audit.json")
        state = "blocked" if report["errors"] else "pending"
        if state == "pending" and "review.html" not in manifest["snapshot"]:
            state = "fixture_only"
        log = case / "decisions.jsonl"
        if log.is_file() and state == "pending":
            last = json.loads(log.read_text(encoding="utf-8").splitlines()[-1])
            if last["revision"] == rev:
                state = last["action"]
    print(f"{rev}  {state}")
    return rev, state


def decide(case, args):
    current, state = status(case)
    if args.file:
        choice = read_json(args.file)
    else:
        choice = {
            "revision": args.approve or args.changes,
            "note": args.note,
            "action": "approved" if args.approve else "changes_requested",
        }
    require(
        choice["revision"] == current and state not in ("needs_review", "fixture_only"),
        "Decision does not match the current review",
    )
    action = choice["action"]
    require(action in ("approved", "changes_requested"), "Unsupported decision")
    require(
        action != "approved" or state != "blocked",
        "Fix blocking issues before approval",
    )
    note = choice.get("note", "")
    require(isinstance(note, str), "Invalid note")
    require(
        action != "changes_requested" or note.strip(), "Describe the requested changes"
    )
    row = {
        "revision": current,
        "action": action,
        "note": note,
        "at": datetime.now(UTC).isoformat(),
    }
    with (case / "decisions.jsonl").open("a", encoding="utf-8") as f:
        print(json.dumps(row, ensure_ascii=False), file=f)
    print(action)


def main():
    if sys.argv[1:2] == ["episode"]:
        from episode import main as episode_main

        return episode_main(sys.argv[2:])
    if sys.argv[1:2] == ["tooling"]:
        from tooling import main as tooling_main

        return tooling_main(sys.argv[2:])
    if sys.argv[1:2] == ["line"]:
        from line import main as line_main

        return line_main(sys.argv[2:])
    if sys.argv[1:2] == ["case"]:
        from inspection import verify

        print(json.dumps(verify(), indent=2))
        return 0
    ap = argparse.ArgumentParser(description=__doc__)
    commands = ap.add_subparsers(dest="cmd", required=True)
    for cmd, help_text in (
        ("init", "Index inputs for a new case"),
        ("example", "Create the self-contained three-finger example"),
        ("review", "Audit and render a versioned offline review"),
        ("status", "Check the current revision and decision"),
        ("decide", "Record the user's decision for a specific review"),
        ("trial", "Run only the approved simulation schedule"),
        ("view", "Explore the current scene in the MuJoCo viewer"),
    ):
        sub = commands.add_parser(cmd, help=help_text)
        sub.add_argument("case", type=Path)
        if cmd == "init":
            brief = sub.add_mutually_exclusive_group(required=True)
            brief.add_argument("--brief")
            brief.add_argument("--brief-file", type=Path)
            sub.add_argument("--media", type=Path, nargs="+", default=[])
            sub.add_argument(
                "--samples", type=int, default=6, help="Uniform samples per video"
            )
            sub.add_argument(
                "--at",
                nargs="+",
                type=float,
                default=[],
                help="Extra timestamps in seconds for each input video",
            )
        if cmd == "trial":
            sub.add_argument("--report", action="store_true")
        if cmd == "decide":
            how = sub.add_mutually_exclusive_group(required=True)
            how.add_argument(
                "--file", type=Path, help="Decision JSON from the review page"
            )
            how.add_argument("--approve", metavar="REVISION")
            how.add_argument("--changes", metavar="REVISION")
            sub.add_argument("--note", default="")
    args = ap.parse_args()
    case = args.case.resolve()
    if args.cmd in ("init", "example"):
        prepare(args)
    elif args.cmd == "review":
        return review(case)
    elif args.cmd == "status":
        status(case)
    elif args.cmd == "decide":
        decide(case, args)
    elif args.cmd == "trial":
        rev, state = status(case)
        require(
            state == "approved", "A matching human approval is required before trial"
        )
        spec, _, model = load_case(case)
        require(
            "trial" in spec,
            "No scripted trial specified. Use the approved environment with your controller.",
        )
        require(revision(case)[0] == rev, "Inputs changed during load")
        return 0 if trial(model, spec["trial"], case, rev, report=args.report) else 1
    elif args.cmd == "view":
        from mujoco import viewer

        _, _, model = load_case(case)
        viewer.launch(model=model, data=reset(model))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        ET.ParseError,
        RuntimeError,
        subprocess.CalledProcessError,
        subprocess.TimeoutExpired,
    ) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(2)
