"""One immutable series, sequential fresh processes, one attempt per label."""

import json
import os
import subprocess
import sys
import time
from pathlib import Path

SOURCE = Path(os.environ["SRC"])
ROOT = Path(os.environ["OUT"])


def frozen():
    subprocess.run(
        ["shasum", "-a", "256", "-c", "SHA256SUMS"],
        cwd=SOURCE,
        check=True,
        stdout=subprocess.DEVNULL,
    )


def invoke(folder, label, stage, *args):
    with (folder / f"{label}.{stage}.log").open("x") as log:
        return subprocess.run(
            [sys.executable, "-Bu", "-m", stage, *args, label],
            env=dict(os.environ, OUT=str(folder)),
            stdout=log,
            stderr=subprocess.STDOUT,
        ).returncode


def attempt(folder, label, mode):
    frozen()
    before = time.monotonic_ns()
    status = invoke(folder, label, "home", mode)
    done = time.monotonic_ns()
    result = dict(
        label=label, home_exit=status, process_s=(done - before) / 1e9, passed=False
    )
    journal = folder / label / "journal.jsonl"
    if journal.exists():
        with journal.open() as stream:
            for line in stream:
                try:
                    row = json.loads(line)
                except ValueError:
                    break
                if row["event"] == "home":
                    result["init_s"] = (row["data"]["zero_ns"] - before) / 1e9
                if row["event"] == "clock":
                    result["timing"] = row["data"]
                    result["cleanup_s"] = (
                        result["process_s"] - result["init_s"] - row["data"]["wall_s"]
                    )
                if row["event"] == "end":
                    result["status"] = row["data"]["status"]
    if (folder / label / "seal.json").exists():
        before = time.monotonic()
        rc = invoke(folder, label, "audit")
        result.update(audit_exit=rc, audit_s=time.monotonic() - before)
        if rc == 0:
            score = json.loads((folder / f"{label}.score.json").read_text())
            result.update(
                passed=status == 0 and score["formal_pass"],
                timing=score["timing"],
                paired=[e["paired"] for e in score["snaps"] if e["paired"]],
                checks=score["checks"],
                seal=score["seal"],
            )
    return result


def main():
    if not __debug__ or sys.argv[1:] != ["--formal-five"]:
        raise SystemExit("use --formal-five for the single authorized series")
    start = time.monotonic()
    frozen()
    folder = ROOT / "formal_five"
    folder.mkdir()
    results = []
    with (folder / "results.jsonl").open("x") as out:
        for i in range(1, 6):
            result = attempt(folder, f"round{i}", "formal")
            print(json.dumps(result), file=out, flush=True)
            print(json.dumps(result), flush=True)
            results.append(result)
            if result.get("status") == "cancelled":
                break
    total = dict(
        batch_wall_s=time.monotonic() - start,
        rounds=results,
        passed=sum(r["passed"] for r in results),
    )
    with (folder / "summary.json").open("x") as out:
        json.dump(total, out, indent=2)
    print(total["batch_wall_s"], total["passed"], len(results))


if __name__ == "__main__":
    main()
