"""Independent post-seal replay. The authorized pad is a separate assistance item."""

import copy
import gzip
import hashlib
import json
import sys
from collections import Counter, deque
from pathlib import Path

import numpy as np

import pad_fixture
from bh03_open_exam import SITES, Exam, fits
from station import home, mj


def digest(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def examiner(m, events):
    ex = Exam(m, events.append)
    for j, b in enumerate(m.geom_bodyid):
        name = m.body(m.body_weldid[b]).name
        if name in [
            s + "_" + f for s in ("left", "right") for f in ("f1", "f2", "thumb")
        ] + ["product_f1"]:
            ex.names[j] = name
    return ex


def score(folder):
    seal = json.loads((folder / "seal.json").read_text())
    if not {"events.jsonl", "controls.gz"} <= seal.keys() or set(seal) - {
        "events.jsonl",
        "controls.gz",
        "pad.npz",
    }:
        raise ValueError("incomplete trace")
    if any(digest(folder / k) != v for k, v in seal.items()):
        raise ValueError("seal mismatch")
    counts = Counter()
    calls = []
    grid_ids = set()
    grid_counts = Counter()
    delay = []
    starts = []
    ends = []
    pad = []
    with (folder / "events.jsonl").open() as f:
        for row in map(json.loads, f):
            event = row["event"]
            counts[event] += 1
            if event == "sample" and row["kind"] == "grid":
                grid_ids.add(row["id"])
            if row.get("id") in grid_ids:
                grid_counts[event] += 1
                if (
                    event == "returned"
                    and row.get("source") == "codex_exec"
                    and row.get("output")
                ):
                    grid_counts["astra_decisions"] += 1
            if event == "start":
                starts.append(row)
            if event == "end":
                ends.append(row)
            if event == "assist":
                pad.append(row["record"])
            if event == "returned":
                calls.append(row["latency_s"])
                if row.get("source") == "codex_exec" and row.get("output"):
                    counts["astra_decisions"] += 1
            if event == "committed" and row.get("response_s") is not None:
                delay.append(row["response_s"])
    (start,) = starts
    (end,) = ends
    if start["freeze"] != digest(Path("SHA256SUMS")) or len(pad) != int(
        "pad.npz" in seal
    ):
        raise ValueError("wrong version or assistance")
    for line in Path("SHA256SUMS").read_text().splitlines():
        h, name = line.split(maxsplit=1)
        if digest(Path(name)) != h:
            raise ValueError("changed dependency")
    m, d = home()
    model = copy.copy(m)
    jd = mj.MjData(model)
    mj.mj_copyData(jd, model, d)
    events = []
    ex = examiner(model, events)
    stable = deque(maxlen=201)
    diverged = None
    installed = False

    def install():
        nonlocal installed
        if pad and pad[0]["ms"] == round(d.time * 1000):
            with np.load(folder / "pad.npz") as z:
                if pad_fixture.replay(m, d, z) != pad[0]:
                    raise ValueError("fixture mismatch")
            pad_fixture.apply(model, jd)
            ex.done.add("pad")
            eq = model.equality("fasten_pad").id
            ex.active[eq] = True
            ex.expected[eq] = model.eq_data[eq]
            installed = True

    n = end["ms"]
    with gzip.open(folder / "controls.gz", "rb") as f:
        for t in range(n):
            install()
            d.ctrl[:] = jd.ctrl[:] = np.frombuffer(f.read(8 * m.nu), "<f8")
            ex.update(jd)
            mj.mj_step(m, d)
            mj.mj_step(model, jd)
            if f.read(32) != hashlib.sha256(d.qpos.tobytes()).digest():
                raise ValueError("replay divergence at " + str(t + 1))
            if diverged is None and (
                not np.array_equal(d.qpos, jd.qpos)
                or not np.array_equal(d.eq_active, jd.eq_active)
            ):
                diverged = t + 1
            if (t + 1) % 10 == 0 or t + 1 == n:
                stable.append(
                    all(
                        fits(d, parent, site, off, 2, 3)
                        for site, (parent, off) in SITES.items()
                    )
                )
        install()
        if f.read(1) or installed != bool(pad):
            raise ValueError("length or assistance")
    marks = {r["joint"].removeprefix("fasten_"): r for r in events}
    required = [
        "scraped",
        "removed",
        "drive",
        "pin",
        "link",
        "bent",
        "touch_test",
        "module_test",
        *SITES,
        "rest",
        "load",
        "release",
    ]
    checks = {k: k in marks for k in required}
    for i in range(6):
        ev = marks.get(f"tight_{i}", {})
        checks[f"screw_{i}"] = bool(
            ev.get("paired_s", 0) >= 1.5
            and ev["turn_rad"] >= 7.9 * np.pi
            and 1.95 <= ev["feed_mm"] <= 2.06
            and d.joint(f"turn_{i}").qpos[0] >= 7.9 * np.pi
        )
    checks.update(
        stable=len(stable) == 201 and all(stable),
        load_then_release=checks["load"]
        and checks["release"]
        and marks["load"]["time"] < marks["release"]["time"],
    )
    return dict(
        development=start["development"],
        mode=start["mode"],
        sim_ms=n,
        wall_s=end["wall"],
        blocked_s=end["blocked_s"],
        nonblocked_s=end["wall"] - end["blocked_s"],
        counts=dict(counts),
        periodic=dict(grid_counts),
        actions=end["actions"],
        recoveries=end["recoveries"],
        call_latency_s=calls,
        anomaly_to_commit_s=delay,
        assist=pad,
        manual_pad_credit=False,
        replay_exact=True,
        exam_divergence_ms=diverged,
        exam_receipts=events,
        checks=checks,
        passed=not start["development"]
        and diverged is None
        and installed
        and all(checks.values()),
    )


if __name__ == "__main__":
    print(json.dumps(score(Path(sys.argv[1])), ensure_ascii=False))
