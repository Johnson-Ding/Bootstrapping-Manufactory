"""Replay authorized MuJoCo inputs. A policy never calls this module."""

import json
import copy
import hashlib
import tempfile
from pathlib import Path
import numpy as np
import mujoco as mj
from ..hand.bh03_exam import SITES, pose
from ..hand.bh03_open_exam import Exam
from .segments import Segments

FINGERS = tuple(s + "_" + f for s in ("right", "left") for f in ("f1", "f2", "thumb"))


def stages(rows):
    keys = ["contact", "grip", "lift", "hold", "carry", "place"]
    out = dict.fromkeys(keys, None)
    base = None
    prev = pair = stable = release = 0
    drop = None
    floor = None
    for t, obj, hand, gap, contact, opposed, free, supported in rows:
        if base is None:
            base = obj.copy()
            floor = gap
        if contact and out["contact"] is None:
            out["contact"] = t
        if opposed:
            if not pair:
                ref = hand.copy()
                start = obj.copy()
            pair += 1
        else:
            pair = 0
        if pair >= 100 and out["grip"] is None:
            out["grip"] = t
        lifted = (
            pair >= 100
            and free
            and gap - floor >= 15
            and obj[2] - base[2] >= 15
            and hand[2] - ref[2] >= 15
            and np.linalg.norm(obj - start - (hand - ref)) <= 8
        )
        if lifted and out["lift"] is None:
            out["lift"] = t
        stable = stable + 1 if lifted else 0
        if stable >= 500 and out["hold"] is None:
            out["hold"] = t
        if (
            stable >= 500
            and np.linalg.norm((obj - start)[:2]) >= 30
            and out["carry"] is None
        ):
            out["carry"] = t
        if out["lift"] and not opposed and not supported and drop is None:
            drop = t
        if out["carry"] and not contact and supported and drop is None:
            if not release:
                placed = obj.copy()
            release = release + 1 if np.linalg.norm(obj - placed) < 2 else 0
            if release >= 300 and out["place"] is None:
                out["place"] = t
        else:
            release = 0
    return dict(**out, drop=drop)


def required_for(revision):
    if revision != "N1-Maker":
        raise ValueError("unsupported revision")
    pickup = ["opened", "scraped", "removed", "closed"]
    return [
        *pickup,
        "drive",
        "link",
        "pin",
        "pad",
        "bent",
        "touch_test",
        "module_test",
        *SITES,
        "rest",
        "load",
        "release",
    ]


def assess(m, revision, data, receipts, events, recorded, elapsed):
    d = mj.MjData(m)
    marks = {e["joint"].removeprefix("fasten_"): e for e in receipts}
    required = required_for(revision)
    checks = {k: k in marks for k in required}
    for j in range(6):
        r = marks.get("tight_" + str(j), {})
        checks["screw_" + str(j)] = bool(
            r.get("paired_s", 0) >= 1.5
            and r.get("turn_rad", 0) >= 7.9 * np.pi
            and 1.95 <= r.get("feed_mm", 0) <= 2.06
            and data.size
            and data[-1, 7 + m.joint("turn_" + str(j)).qposadr[0]] >= 7.9 * np.pi
        )
    checks["load_then_release"] = (
        "release" in marks
        and "load" in marks
        and marks["release"]["time"] > marks["load"]["time"]
    )
    final = {}
    for b, (parent, offset) in SITES.items():
        samples = []
        for row in data[-201:]:
            d.qpos[:] = row[7:]
            mj.mj_kinematics(m, d)
            pt, M = pose(d, parent, b)
            samples.append(
                [
                    np.linalg.norm(1000 * pt - offset),
                    np.degrees(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1))),
                ]
            )
        checks["stable_" + b] = False
        if len(samples) == 201:
            mm, deg = np.max(samples, axis=0)
            final[b] = [float(mm), float(deg)]
            checks["stable_" + b] = bool(mm <= 2 and deg <= 3)

    checks["recorded"] = recorded == len(events) > 0
    return dict(
        revision=revision,
        passed=all(checks.values()),
        checks=checks,
        final_mm_deg=final,
        seconds=elapsed,
    )


def stamp(m):
    buf = np.empty(mj.mj_sizeModel(m), np.uint8)
    mj.mj_saveModel(m, None, buf)
    return hashlib.sha256(buf).hexdigest()


def verify(p, receipt):
    raw = (p / "seal.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != receipt:
        raise ValueError("receipt mismatch")
    seal = json.loads(raw)
    for name in ("events.jsonl", "states.bin", "freeze.json"):
        with (p / name).open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != seal[name]:
                raise ValueError("invalid seal: " + name)
    proto = json.loads((p / "freeze.json").read_text())
    if (
        proto.get("version") not in ("3.0", "3.1", "3.2", "3.2.1", "3.2.2", "3.2.3")
        or proto.get("revision") != "N1-Maker"
    ):
        raise ValueError("requires N1-Maker v3")
    with (p / "events.jsonl").open() as stream:
        events = [
            r
            for r in map(json.loads, stream)
            if r["event"]
            in ("decision", "return", "request", "end", "invalid", "closed", "reject")
        ]
    if (
        len(events) < 2
        or [r["event"] for r in events[-2:]] != ["end", "closed"]
        or any(r["event"] == "invalid" for r in events)
    ):
        raise ValueError("invalid or incomplete episode")
    return proto, events


def replay(p, work, m, receipt):
    proto, ev = verify(p, receipt)
    if m.nsensordata != 24 or m.opt.timestep != 0.001:
        raise ValueError("expected N1 sensor layout and 1 ms step")
    if stamp(m) != proto["model"]:
        raise ValueError("model mismatch")
    n = ev[-1]["ms"]
    if (p / "states.bin").stat().st_size != n * (m.nq + m.nu) * 8:
        raise ValueError("trace length")
    data = (
        np.memmap(p / "states.bin", dtype="<f8", mode="r", shape=(n, m.nq + m.nu))
        if n
        else []
    )
    actual = mj.MjData(m)
    private = copy.copy(m)
    jd = mj.MjData(private)
    for model, d in ((m, actual), (private, jd)):
        mj.mj_resetDataKeyframe(model, d, model.key("home").id)
        mj.mj_forward(model, d)
    marks = []
    ex = Exam(private, marks.append)
    for j, b in enumerate(m.geom_bodyid):
        name = m.body(m.body_weldid[b]).name
        if name in (*FINGERS, "product_f1"):
            ex.names[j] = name
    target = m.body("scraper").id
    ids = np.where(
        (m.geom_bodyid == target) & ((m.geom_contype | m.geom_conaffinity) != 0)
    )[0]
    center, ext = m.geom_aabb[ids, :3], m.geom_aabb[ids, 3:]
    segments = {s: Segments() for s in ("left", "right")}
    # Keep the frozen whole-episode predicate separately. Its lift baseline
    # is Home, whereas each regrasp starts at the new local support height.
    old = {
        s: np.memmap(work / (s + ".rows"), mode="w+", shape=(n, 11), dtype="<f8")
        if n
        else []
        for s in segments
    }
    buf = np.zeros(6)
    divergence = None
    diff = peak = 0.0
    trace = np.lib.format.open_memmap(
        work / "trace.npy", mode="w+", dtype="<f8", shape=((n + 9) // 10, m.nq + 7)
    )
    for t, row in enumerate(data, 1):
        if not np.isfinite(row).all():
            raise ValueError("nonfinite sample")
        d = actual
        d.ctrl[:] = row[m.nq :]
        mj.mj_step(m, d)
        diff = max(diff, float(np.max(abs(d.qpos - row[: m.nq]))))
        if not np.isfinite(d.qpos).all() or diff >= 1e-9:
            raise ValueError(f"replay divergence at {t}")
        if t % 10 == 0 or t == n:
            trace[(t - 1) // 10] = np.r_[d.time, np.zeros(6), d.qpos]
        peak = max(peak, float(max(d.sensordata[:6] + d.sensordata[6:12])))
        forces = {}
        for j, c in enumerate(d.contact):
            x, y = (ex.names[g] for g in c.geom)
            if "scraper" not in (x, y):
                continue
            other = y if x == "scraper" else x
            mj.mj_contactForce(m, d, j, buf)
            forces[other] = forces.get(other, 0.0) + float(buf[0])
        axis = d.geom_xmat[ids, 6:9]
        low = float(
            (d.geom_xpos[ids, 2] + (axis * center - abs(axis) * ext).sum(1)).min()
            * 1000
        )
        for side, log in segments.items():
            names = [side + "_" + k for k in ("f1", "f2", "thumb")]
            f1, f2, thumb = (forces.get(k, 0) for k in names)
            free = not any(v > 0.01 for k, v in forces.items() if k not in names)
            obj = d.xpos[target] * 1000
            wrist = d.site(side + "_tcp").xpos * 1000
            flags = (
                max(f1, f2, thumb) > 0.01,
                thumb > 0.1 and f1 + f2 > 0.1,
                free,
                forces.get("world", 0) > 0.01,
            )
            log.add(t, obj, wrist, low, *flags)
            old[side][t - 1] = (*obj, *wrist, low, *flags)
        jd.ctrl[:] = d.ctrl
        ex.update(jd)
        mj.mj_step(private, jd)
        if divergence is None and not np.array_equal(jd.eq_active, d.eq_active):
            divergence = t
    trace.flush()
    decisions = [x for x in ev if x["event"] == "decision"]
    ends = {x["seq"]: x for x in ev if x["event"] == "return"}
    actions = []
    for x in decisions:
        y = ends[x["seq"]]
        if not (0 <= x["ms"] <= y["ms"] <= n):
            raise ValueError("bad action interval")
        actions.append(
            {
                "start": x["ms"],
                "end": y["ms"],
                "stage": x.get("stage"),
                "phase": x.get("phase"),
                "reason": y["reason"],
            }
        )
    strict = assess(
        m, proto["revision"], trace, marks, decisions, len(actions), n / 1000
    )
    physical = (
        None
        if divergence
        else all(
            v for k, v in strict["checks"].items() if k not in ("opened", "closed")
        )
    )
    original = {
        s: stages((i, x[:3], x[3:6], *x[6:]) for i, x in enumerate(a, 1))
        for s, a in old.items()
    }
    return {
        "grasp": original,
        "ms": n,
        "end": ev[-2]["reason"],
        "requests": [x for x in ev if x["event"] == "request"],
        "segments": {k: v.rows for k, v in segments.items()},
        "actions": actions,
        "strict": strict,
        "physical": physical,
        "lock_divergence_ms": divergence,
        "marks": marks,
        "replay_error": diff,
        "peak_N": peak,
        "unverified_claim": ev[-2]["reason"] == "completion_claim" and not physical,
    }


def audit(path, model, receipt):
    with tempfile.TemporaryDirectory() as tmp:
        return replay(Path(path), Path(tmp), model, receipt)
