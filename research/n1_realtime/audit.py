"""Independent post-seal measurement. No controller imports or simulator snapshots."""

import hashlib
import json
import os
import sys
from collections import Counter
from pathlib import Path

import numpy as np

from scene import mj, model, start
from snaps import MATES, SIDES, F, L, Mechanism, P, angle, norm, opposed
from timing import verify_ticks

OUT = Path(os.environ["OUT"])
SRC = Path(os.environ["SRC"])
STEPS = "acquire scrape extract seat_link brace seat_f2 f1 thumb present load release".split()
BLOCK = "test30"
HOLD = ["product_f1", "sense_pad", "product_thumb"]
PRODUCT = set(HOLD + [P, L, F, "BH_f1", "BH_thumb", "product_f2", "product_rotor"])


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify(path):
    seal = json.loads((path / "seal.json").read_text())
    assert set(seal["files"]) == {"journal.jsonl", "states.bin", "ticks.bin"}
    for n, h in seal["files"].items():
        assert sha(path / n) == h, n
    tip = None
    hist = []
    plans = {}
    accepted = []
    grid = []
    feedback = {}
    pickups = []
    rec = []
    ms = 0
    active = []
    grid_calls = []
    counts = Counter()
    received, sent, sampled, dropped = set(), set(), {}, set()
    clock = None
    wall = idle = 0
    waiting = False
    first = None
    with (path / "journal.jsonl").open("rb") as stream:
        for raw in stream:
            e = json.loads(raw)
            assert e["t"] >= ms
            if waiting:
                idle += e["t"] - ms
            ms = e["t"]
            assert e["wall"] >= wall
            wall = e["wall"]
            k, a = e["event"], e["data"]
            if tip is None:
                assert k == "home" and ms == 0
                home = a
                assert set(home["source"]) == {
                    p.name
                    for p in SRC.iterdir()
                    if p.suffix == ".py"
                    or p.name in ("run", "SKILLS.md", "CONTRACT.md")
                }
                for name, h in home["source"].items():
                    assert sha(SRC / name) == h, name
            else:
                assert e["prev"] == tip
            tip = hashlib.sha256(raw.rstrip(b"\n")).hexdigest()
            counts[k] += 1
            if k == "clock":
                assert clock is None
                clock = a
                assert a["idle_ms"] == idle and a["active_ms"] == ms - idle
            if k == "hold":
                waiting = True
            if k == "resume":
                waiting = False
            if k == "recover":
                active.clear()
            if k == "sample":
                assert a["id"] not in sampled
                sampled[a["id"]] = (ms, a["kind"])
            if k == "dispatch":
                assert a["id"] in sampled
                sent.add(a["id"])
            if k == "unsent":
                dropped.add(a["id"])
            if k == "turn_started":
                assert a["id"] in sent
                received.add(a["id"])
            if k == "grid":
                grid.append(ms)
            if k == "system0":
                feedback[ms] = a
            if k == "returned" and a.get("source") == "codex_exec":
                assert a["id"] in received and json.loads(a["raw"]) == a["output"]
                counts["decisions"] += 1
                assert a["requested_model"] == "gpt-6.3-astra"
                plans[a["id"]] = a["output"]
            if k == "returned" and a.get("source") == "test_double":
                assert home["kind"] in ("dev", "recovery") and not home["online"]
                plans[a["id"]] = a["output"]
            if k == "sample" and a["kind"] == "grid":
                grid_calls.append(ms)
            if k == "skill" and (home["online"] or home["kind"] in ("dev", "recovery")):
                assert active and active.pop(0) == a["name"]
            if k == "committed":
                if first is None:
                    first = ms
                t0, kind = sampled[a["id"]]
                assert kind in ("idle", "recover", "renew") and ms - t0 <= 45000
                assert plans[a["id"]]["decision"] == "plan"
                active.extend(a["steps"])
                assert active == a["remaining"]
                assert plans[a["id"]]["steps"] == a["steps"]
                accepted.append(a)
            if k == "boundary":
                assert a["history"][: len(hist)] == hist
                hist = a["history"]
            if k == "grasp":
                pickups.append([ms, a["part"]])
            if k in ("recover", "alternate"):
                rec.append([ms, k, a])
    assert tip == seal["tip"] and k == "end" and ms > 0
    assert grid == list(range(200, ms + 1, 200))
    if home["online"] or home["kind"] in ("dev", "recovery"):
        assert grid_calls == grid
    assert list(feedback) == list(range(0, ms + 1, 10))
    assert sent.isdisjoint(dropped) and sent | dropped == sampled.keys()
    assert counts["dispatch"] == len(sent) and counts["unsent"] == len(dropped)
    assert clock is not None
    a["timing"] = dict(clock, first_commit_ms=first, events=dict(counts))
    return home, a, ms, hist, feedback, accepted, pickups, rec


class Span:
    def __init__(self):
        self.count = 0
        self.best = {"ms": 0}

    def add(self, t, ok, *values):
        if not ok:
            self.count = 0
            return
        self.low = np.minimum(self.low, values) if self.count else np.array(values)
        self.count += 1
        if self.count > self.best["ms"]:
            self.best = dict(
                start=t - self.count + 1, end=t, ms=self.count, minima=self.low.tolist()
            )


def replay(path):
    home, end, n, hist, feedback, accepted, pickups, rec = verify(path)
    m = model()
    d = start(m)
    assert abs(m.body(BLOCK).mass[0] - 0.03) < 1e-9
    assert (path / "states.bin").stat().st_size == n * 8 * (m.nq + m.nu)
    tape = np.memmap(path / "states.bin", "<f8", "r", shape=(n, m.nq + m.nu))
    timing = end["timing"]
    timing["encoder_motion_ms"] = verify_ticks(path, n, timing, tape)
    device = Mechanism(m, audit=True)
    rest, load, release = Span(), Span(), Span()
    marks = {}
    held = {}
    tool = "scraper"
    first = None
    stroke = peak = 0.0
    robot = {
        name
        for name in device.names
        if name.startswith(("right", "left", "link_", "FT_SENSOR", "base", "wheel_"))
    }
    flex = [m.joint("product_" + s + "_flex").qposadr[0] for s in ["f1", "f2", "thumb"]]
    frames = 0
    full_stroke = 0.0
    strongest = Span()
    for t, row in enumerate(tape):
        if t % 10 == 0:
            a = d.sensordata
            assert np.array_equal(np.clip(a[:6] + a[6:12], 0, 25), feedback[t]["load"])
        d.ctrl[:] = row[m.nq :]
        f = device.forces(d)

        def grasp(n):
            return any(min(opposed(f, s, n)) > 0.12 for s in SIDES)

        if "pickup" not in marks and "blade" in marks:
            full_stroke = max(full_stroke, 805.0 - d.body(L).xpos[0] * 1000)
        if "outside" not in marks:
            knife = grasp("handle")
            if knife and d.body(tool).xpos[2] > 0.8795 and f["receiver", tool] < 0.01:
                marks.setdefault("lift_knife", t)
            x = d.body(L).xpos[0] * 1000
            if knife and f["blade", L] > 0.03 and "lift_knife" in marks:
                peak = max(peak, f["blade", L])
                if first is None:
                    first = x
                stroke = max(stroke, first - x)
                if stroke >= 20:
                    marks.setdefault("blade", t)
            if "blade" in marks and x + 125 < 710:
                marks["outside"] = t
        if (
            "outside" in marks
            and "link" not in device.lock
            and grasp(L)
            and d.body(L).xpos[2] > 0.8435
        ):
            marks.setdefault("pickup", t)
        if "link" in device.lock:
            for name in (F, "BH_f1", "BH_thumb"):
                if (
                    name not in held
                    and name not in device.lock
                    and grasp(L if name == F else name)
                    and d.body(name).xpos[2] > 0.80
                ):
                    held[name] = t
        device.tick(d, t, f)
        if len(device.lock) == 4:
            stable = all(
                norm(p) <= 2 and angle(R) <= 3
                for p, R in (device.pose(d, key) for key in MATES)
            )
            free = all(
                v < 1e-7
                for (a, b), v in f.items()
                if a in robot and b in PRODUCT | {BLOCK}
            )
            clear = (
                min(norm(d.site(s + "_tcp").xpos - d.body(P).xpos) for s in SIDES)
                > 0.19
            )
            good = stable and free and clear
            if "rest" not in marks:
                rest.add(t, good and f["bench", BLOCK] > 0.05)
                if rest.count >= 2000:
                    marks["rest"] = t
            z = d.body(BLOCK).xpos[2] * 1000
            forces = [f[BLOCK, h] for h in HOLD]
            only = all(
                v <= 1e-7 for (a, b), v in f.items() if a == BLOCK and b not in HOLD
            )
            load.add(
                t,
                good and "rest" in marks and only and z > 823 and min(forces) > 0.1,
                z,
                *forces,
            )
            strongest.add(
                t,
                good and "rest" in marks and only and z > 823 and min(forces) > 0.13,
                z,
                *forces,
            )
            if load.count >= 2000:
                marks.setdefault("load", t)
            release.add(
                t,
                good
                and "load" in marks
                and z < 810
                and f["bench", BLOCK] > 0.05
                and max(d.qpos[flex]) < -0.05
                and sum(forces) + f[BLOCK, L] < 0.01,
                f["bench", BLOCK],
            )
        mj.mj_step(m, d)
        assert np.array_equal(row[: m.nq], d.qpos), t
        assert not d.warning.number.any()
        frames += 1
    assert [dict(s, paired=None) for s in device.events] == end["snaps"]
    checks = dict(
        knife="lift_knife" in marks,
        scrape="blade" in marks,
        remove="outside" in marks,
        printed="pickup" in marks and "link" in device.lock,
        modules=len(held) == 3 and len(device.lock) == 4,
        bimanual=bool(device.both),
        rest="rest" in marks,
        load="load" in marks,
        release=release.count >= 200,
        continuous=list(dict.fromkeys(hist))
        in (STEPS, STEPS[:6] + ["thumb", "f1"] + STEPS[8:])
        and end["status"] == "submitted",
    )
    formal = home["kind"] == "formal"
    eligible = (
        formal
        and home["online"]
        and bool(accepted)
        and timing["active_ms"] > 0
        and timing["encoder_motion_ms"] > 0
    )
    return dict(
        kind=home["kind"],
        elapsed_ms=frames,
        timing=timing,
        real_astra=home["online"],
        status=end["status"],
        checks=checks,
        development_pass=not formal and all(checks.values()),
        formal_pass=eligible and all(checks.values()),
        marks_ms=marks,
        held_ms=held,
        blade_mm=stroke,
        blade_peak_N=peak,
        snaps=device.events,
        full_stroke_mm=full_stroke,
        margin_013N=strongest.best,
        rest=rest.best,
        load_mm_f1_pad_thumb_N=load.best,
        released_N=release.best,
        grabs=pickups,
        recovery=rec,
        plans=len(accepted),
        seal=sha(path / "seal.json"),
    )


if __name__ == "__main__":
    label = sys.argv[1]
    if not __debug__ or not label.isidentifier():
        raise ValueError("invalid input")
    result = replay(OUT / label)
    s = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    dest = OUT / (label + ".score.json")
    if dest.exists():
        assert json.loads(dest.read_text()) == result, "existing result differs"
    else:
        with dest.open("x") as f:
            f.write(s + "\n")
    print(s)
