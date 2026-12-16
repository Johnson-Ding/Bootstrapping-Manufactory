"""Portable simulation episode boundary. No model, grader or reset handle in actor input."""

import argparse, hashlib, json, math, queue, re, threading
from pathlib import Path
import numpy as np


def encode(x):
    return json.dumps(
        x, sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode()


def sha(b):
    return hashlib.sha256(b).hexdigest()


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def freeze(environment, exam, placement, *, vision_only=True, seed=0):
    """Caller supplies complete versioned JSON inputs, including external resource digests."""
    inputs = dict(environment=environment, exam=exam, placement=placement)
    check(all(isinstance(v, dict) and v for v in inputs.values()), "empty input")
    check(type(seed) == int and type(vision_only) == bool, "invalid options")
    steps = exam.get("steps", [])
    check(
        isinstance(steps, list)
        and all(type(k) == str and k for k in steps)
        and len(set(steps)) == len(steps),
        "steps",
    )
    return encode(
        dict(
            schema=1,
            inputs=inputs,
            revisions={k: sha(encode(v)) for k, v in inputs.items()},
            vision_only=vision_only,
            seed=seed,
            period_ms=200,
        )
    )


class Recorder:
    """The trusted adapter alone supplies post-step evidence."""

    def __init__(self, folder, snapshot):
        folder.mkdir(parents=True, exist_ok=False)
        self.folder = folder
        (folder / "freeze.json").write_bytes(snapshot)
        self.stream = (folder / "events.jsonl").open("xb")
        self.hash = hashlib.sha256()
        self.snapshot = sha(snapshot)

    def note(self, ms, event, **fields):
        line = encode(dict(ms=ms, event=event, **fields)) + b"\n"
        self.stream.write(line)
        self.hash.update(line)

    def close(self, ms, kind, reason):
        check(
            kind in ("completed", "user_abort", "unable", "infrastructure")
            and isinstance(reason, str)
            and reason.strip(),
            "termination",
        )
        self.note(ms, "end", kind=kind, reason=reason)
        self.stream.close()
        seal = encode(
            {"events.jsonl": self.hash.hexdigest(), "freeze.json": self.snapshot}
        )
        with (self.folder / "seal.json").open("xb") as f:
            f.write(seal)
        return sha(seal)


class Latest:
    def __init__(self):
        self.q = queue.Queue(maxsize=1)

    def offer(self, x):
        try:
            self.q.put_nowait(x)
        except queue.Full:
            try:
                self.q.get_nowait()
            except queue.Empty:
                pass
            self.q.put_nowait(x)

    def get(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None


class Brain:
    """Nonblocking single-producer latest-frame and latest-intent channels."""

    def __init__(self, policy):
        self.frames = Latest()
        self.mail = Latest()

        def worker():
            while True:
                sample = self.frames.q.get()
                if sample is None:
                    return
                try:
                    goal = policy(sample)
                    if goal is not None:
                        self.mail.offer((sample["ms"], json.loads(encode(goal))))
                except Exception as exc:
                    self.mail.offer((sample["ms"], {"error": type(exc).__name__}))
                    return

        self.thread = threading.Thread(target=worker, daemon=True)
        self.thread.start()


def execute(folder, snapshot, port, policy):
    """Trusted port advances one ms per tick. Policy sees only detached sensor packets."""
    frozen = json.loads(snapshot)
    rec = Recorder(folder, snapshot)
    brain = Brain(policy)
    t = 0
    goal = None
    since = 0
    epoch = 0
    kind = "infrastructure"
    reason = "interrupted"
    try:
        while True:
            end = port.termination()
            if end:
                kind, reason = end
                check(
                    kind in ("completed", "user_abort", "unable", "infrastructure")
                    and isinstance(reason, str)
                    and reason.strip(),
                    "missing termination reason",
                )
                break
            if t % 200 == 0:
                frame = port.observe()
                fields = (
                    ["rgb", "depth"]
                    if frozen["vision_only"]
                    else ["rgb", "depth", "joints", "touch"]
                )
                packet = json.loads(encode({k: frame[k] for k in fields if k in frame}))
                check("rgb" in packet, "missing image")
                brain.frames.offer(dict(ms=t, **packet))
                rec.note(t, "check")
            response = brain.mail.get()
            if response:
                stamp, cmd = response
                if "error" in cmd:
                    raise RuntimeError("policy unavailable")
                if stamp >= epoch:
                    if (
                        set(cmd) != {"target", "timeout_ms"}
                        or type(cmd["timeout_ms"]) != int
                        or cmd["timeout_ms"] <= 0
                        or not port.valid(cmd["target"])
                    ):
                        rec.note(t, "reject")
                    else:
                        goal = cmd
                        since = t
                        rec.note(t, "decision", goal=goal, observation_ms=stamp)
            signal = port.signal()
            if signal == "lost" or (goal and t - since >= goal["timeout_ms"]):
                epoch = t + 1
                goal = None
                since = t
                rec.note(
                    t, "replan", reason="lost" if signal == "lost" else "action_timeout"
                )
                port.recover("lost" if signal == "lost" else "action_timeout")
            if (t - since) % 10 == 0:
                port.servo(goal["target"] if goal else None)
            port.advance()
            t += 1
            rec.note(t, "sample", **port.evidence())
    except KeyboardInterrupt:
        kind, reason = "user_abort", "keyboard interrupt"
    except Exception as exc:
        kind, reason = "infrastructure", type(exc).__name__
    finally:
        brain.frames.offer(None)
    return rec.close(t, kind, reason)


def fixture(folder, variant="place", vision_only=True):
    """Synthetic rows. No simulation, external weights or real trajectories."""
    check(
        variant in ("place", "push", "drop", "violation", "assembly_error"), "fixture"
    )
    steps = ["align", "seat", "lock"] if variant == "assembly_error" else []
    snap = freeze(
        {"id": "synthetic-bench-v1"},
        {"id": "rigid-v1", "steps": steps},
        {"origin_mm": [0, 0, 0]},
        vision_only=vision_only,
    )
    rec = Recorder(folder, snap)
    for t in range(1, 1201):
        hand = [40 * int(t >= 600), 0, 20 * int(t >= 151)]
        obj = hand.copy()
        if t >= 800 or variant == "push":
            obj[2] = 0
        held = t < (740 if variant == "drop" else 800)
        row = [obj, hand, obj[2], held, held, held, t >= 800]
        rec.note(
            t,
            "sample",
            row=row,
            violations=["forbidden_contact"]
            if variant == "violation" and t == 45
            else [],
            assembly={100: "align", 300: "lock"}.get(t) if steps else None,
        )
    return rec.close(1200, "completed", "fixture exhausted")


def verified(folder, pin):
    def read(name):
        f = folder / name
        check(f.is_file() and not f.is_symlink(), "missing or unsafe evidence")
        return f.read_bytes()

    raw = read("seal.json")
    check(sha(raw) == pin, "wrong receipt")
    seal = json.loads(raw)
    body = read("events.jsonl")
    snap = read("freeze.json")
    check(
        seal == {"events.jsonl": sha(body), "freeze.json": sha(snap)},
        "changed evidence",
    )
    meta = json.loads(snap)
    check(
        freeze(**meta["inputs"], seed=meta["seed"], vision_only=meta["vision_only"])
        == snap,
        "invalid revision",
    )
    events = [json.loads(line) for line in body.splitlines()]
    check(
        events
        and events[-1]["event"] == "end"
        and not any(x["event"] == "end" for x in events[:-1]),
        "unsealed",
    )
    check(
        events[-1].get("kind")
        in ("completed", "unable", "user_abort", "infrastructure")
        and isinstance(events[-1].get("reason"), str)
        and events[-1]["reason"].strip(),
        "invalid termination",
    )
    return meta, events


def score(folder, pin):
    from grasp import stages

    meta, events = verified(folder, pin)
    end = events[-1]
    rows = []
    violations = []
    first = None
    done = []
    steps = meta["inputs"]["exam"].get("steps", [])
    for e in events[:-1]:
        if e["event"] != "sample":
            continue
        t = e["ms"]
        check(type(t) == int and t == len(rows) + 1, "missing or duplicate sample")
        obj, wrist, gap, contact, opposed, free, support = e["row"]
        check(
            all(
                len(v) == 3
                and all(type(a) in (int, float) and math.isfinite(a) for a in v)
                for v in (obj, wrist)
            )
            and type(gap) in (int, float)
            and math.isfinite(gap),
            "invalid pose",
        )
        check(
            all(type(a) == bool for a in (contact, opposed, free, support))
            and (not opposed or contact),
            "invalid contacts",
        )
        rows.append(
            (t, np.array(obj), np.array(wrist), gap, contact, opposed, free, support)
        )
        for rule in e["violations"]:
            violations.append(dict(ms=t, rule=rule))
        actual = e.get("assembly")
        if actual is not None and not first:
            expected = steps[len(done)] if len(done) < len(steps) else None
            if actual == expected:
                done.append(actual)
            else:
                first = dict(ms=t, expected=expected, observed=actual)
    check(len(rows) == end["ms"], "incomplete evidence")
    if not first and len(done) < len(steps):
        first = dict(ms=end["ms"], expected=steps[len(done)], observed=None)
    attempts = []
    offset = 0
    while offset < len(rows):
        # Resume after the loss has settled or a new grasp begins. Do not
        # rebase height on an object still in free fall.
        if offset:
            while offset < len(rows) and not (rows[offset][4] or rows[offset][7]):
                offset += 1
            if offset == len(rows):
                break
        result = stages(rows[offset:])
        attempts.append(result)
        if not result["drop"]:
            break
        offset = result["drop"]
    last = attempts[-1] if attempts else {}
    stage = next(
        (
            k
            for k in ("contact", "grip", "lift", "hold", "carry", "place")
            if not last.get(k)
        ),
        None,
    )
    reason = (
        end["reason"]
        if end["kind"] != "completed"
        else "violation"
        if violations
        else "assembly mismatch"
        if first
        else "drop"
        if last.get("drop")
        else stage or "completed"
    )
    passed = end["kind"] == "completed" and not (
        stage or first or violations or last.get("drop")
    )
    return dict(
        passed=passed,
        stage=stage or ("assembly" if first else "complete"),
        termination=end["kind"],
        reason=reason,
        elapsed_ms=end["ms"],
        attempts=attempts,
        assembly=done,
        first_error=first,
        violations=violations,
        revisions=meta["revisions"],
        receipt=pin,
        rounds=1,
        successes=int(passed),
    )


def main(args):
    p = argparse.ArgumentParser()
    p.add_argument("action", choices=["demo", "score", "replay"])
    p.add_argument("folder", type=Path)
    p.add_argument("--receipt")
    p.add_argument("--variants", nargs="+", default=["place", "drop"])
    p.add_argument("--at", type=int, default=1)
    a = p.parse_args(args)
    if a.action == "demo":
        a.folder.mkdir(parents=True, exist_ok=False)
        results = []
        for i, v in enumerate(a.variants):
            f = a.folder / str(i)
            results.append(score(f, fixture(f, v)))
        result = dict(
            rounds=len(results),
            successes=sum(r["passed"] for r in results),
            results=results,
        )
    elif a.action == "score":
        result = score(a.folder, a.receipt)
    else:
        _, events = verified(a.folder, a.receipt)
        result = [e for e in events if e["ms"] == a.at]
    print(json.dumps(result))
