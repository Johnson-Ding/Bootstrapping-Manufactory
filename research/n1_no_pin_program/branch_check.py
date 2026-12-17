"""Diagnostic forks from sealed v3.2.2 controls. Never a score or live episode."""

import argparse
import json
import hashlib
import numpy as np
from goal_harness import Goal, System0

import offline
from brain import Brain, APPROACHES
from contact_check import Sampler
from live import ROOT, load, mj, verify, Plant
from runtime import Session
from test_search import render, read_hands
from handle import Search
from viewpoints import recovery_views

PAIR = ROOT.parent / "n1_paircheck" / "runs_v322" / "pair01"


class Measurements(Sampler):
    def __init__(self, m):
        super().__init__(m)
        self.contacts = {}
        self.errors = []
        self.ready = False

    def note(self, t, event, **kw):
        super().note(t, event, **kw)
        if event in ("reject", "request", "ik", "end"):
            self.errors.append((t, event, kw.get("reason"), kw.get("error_mm")))

    def append(self, d):
        super().append(d)
        if not self.ready:
            return
        buf = np.zeros(6)
        for j, c in enumerate(d.contact):
            bodies = [self.names[i] for i in c.geom]
            if "scraper" not in bodies:
                continue
            pair = sorted(self.m.geom(i).name or self.names[i] for i in c.geom)
            if "grip" in pair and any(n.startswith("right_") for n in bodies):
                continue
            mj.mj_contactForce(self.m, d, j, buf)
            if buf[0] > 0.01:
                t = round(d.time * 1000)
                v = self.contacts.setdefault(" ".join(pair), [t, t, 0.0])
                v[1:] = [t, max(v[2], float(buf[0]))]


def branch(mode, case):
    p = PAIR / mode
    proto, log = offline.verify(p)
    assert (proto["mode"], proto["version"], proto["seed"]) == (mode, "3.2.2", 0)
    events = list(map(json.loads, (p / "events.jsonl").read_text().splitlines()))
    obs = {e["ms"]: e for e in events if e["event"] == "observe"}
    decisions = [e for e in log if e["event"] == "decision"]

    def when(phase):
        return next(e["ms"] for e in decisions if e["phase"] == phase)

    if case == "carry":
        start = when("preinsert")
    elif case == "release":
        start = when("disengage")
    elif case == "scan":
        start = next(
            e["ms"] for e in decisions if e["phase"] == "scan" and e["ms"] > when("retreat")
        )
    elif case == "fault":
        assert mode == "fusion25" and (p / "CANCEL").exists() and log[-2]["detail"] == "CANCEL"
        start = log[-1]["ms"]
    else:
        raise ValueError(case)
    m = load()
    rows = np.memmap(p / "states.bin", "<f8", "r", shape=(log[-1]["ms"], m.nq + m.nu))
    b = Brain()
    rec = Measurements(m)
    io = Plant(m, rec, mode, verify(mode, 0))
    # Network inference can have multiple invocations at the same simulation instant.
    warm = [e for e in events if e["event"] == "net" and e["ms"] < start][-9:]
    base = next(e for e in decisions if e["phase"] == "align")
    b.pick = np.array(base["goal"]["xyz"]) - APPROACHES[0] - b.bias - [8, 0, -8]
    frames = {e["image"] for e in events if e["event"] == "check"} | set(obs)
    io.camera.start()
    try:
        for i, row in enumerate(rows[:start]):
            while warm and warm[0]["ms"] == i:
                np.testing.assert_allclose(warm.pop(0)["load"], io.channels()[:3])
                io.net.buf.append(np.r_[io.d.qpos[:33], io.channels()].astype("f"))
            io.d.ctrl[:] = row[m.nq :]
            mj.mj_step(m, io.d)
            assert np.array_equal(io.d.qpos, row[: m.nq])
            t = i + 1
            if case == "carry":
                rec.append(io.d)
            if case == "carry" and when("settle") <= t < start and t in frames:
                o = render(io.camera, t, row[: m.nq], {k: io.read(k) for k in io.ids})
                if t in obs:
                    assert o.digest == obs[t]["observation"]["digest"]
                    if t == when("settle"):
                        b.move(o, "close", grip=0.135)
                    a = b.decide(o, "achieved")
                    old = next(e for e in decisions if e["ms"] == t)
                    assert a.phase == old["phase"], (a.phase, old["phase"])
                    np.testing.assert_allclose(a.goal.xyz, old["goal"]["xyz"], atol=1e-6)
                else:
                    assert not b.monitor(o, a)
        assert not warm
        io.steps = start
        rec.ready = True
        io.capture()
        while not io.latest or io.latest.ms != start:
            if io.fault:
                raise io.fault
            io.wait()
        assert io.latest.digest == obs[start]["observation"]["digest"]
        err = []
        if case != "carry":

            def wrist(phase):
                return read_hands(obs[when(phase)])["right"].xyz

            b.search = Search(b.pick + wrist("reseat") - wrist("settle"))
            b.route = 1
            b.pick = None
            b.phase = "reopen" if case == "release" else "retreat"
            if case == "fault":
                b.lookup = (b.stage, "scraper")
                old = [e for e in decisions if e["ms"] == start]
                assert len(old) > 2
                grid = recovery_views(b.search.hint, io.latest.search)
                b.views.cursor = int(
                    np.argmin(
                        [np.linalg.norm(np.array(h) - old[0]["goal"]["aux"]["head"]) for h in grid]
                    )
                )
                s = io.read("right")
                for e in old[:2]:
                    g = Goal(**e["goal"])
                    servo = System0(g, s)
                    x, r, _ = servo.servo(s, np.zeros(3))
                    err.append(
                        [
                            1000 * io.inverse("right", x, r)[1],
                            1000 * io.inverse("right", g.xyz, servo.goal_R)[1],
                        ]
                    )
                assert min(x[0] for x in err) > 0.45
        session = Session(io, rec, b)
        session.last = "achieved"
        checkpoints = []
        start_xyz = io.read("right").xyz.copy()
        first_head = io.latest.search.head
        joint0 = float(io.d.joint("right_arm_1").qpos[0])
        while not session.end:
            session.tick()
            if session.move is not None and session.start == io.steps:
                g = session.move.goal
                if session.seq == 1 and case in ("fault", "scan"):
                    first = next(e for e in decisions if e["ms"] == start)
                    np.testing.assert_allclose(g.xyz, first["goal"]["xyz"], atol=1e-5)
                checkpoints.append(
                    [
                        io.steps,
                        b.phase,
                        np.round(g.xyz, 2).tolist(),
                        round(g.rot[1], 3),
                        np.round(io.read("right").flex, 3).tolist(),
                        b.recovery,
                        b.guard.rise if b.guard else None,
                        io.latest.palms["right"].get("scraper", 0),
                        io.read("right").load.tolist(),
                    ]
                )
                if case == "carry" and b.phase in ("insert", "reseat", "reopen", "scan"):
                    break
                if case != "carry" and (b.phase == "align" or len(b.views.seen) >= 2):
                    break
                if session.seq > 15:
                    raise AssertionError("diagnostic did not resolve")
        result = dict(
            mode=mode,
            case=case,
            diagnostic_only=True,
            sha=hashlib.sha256((ROOT / "SHA256SUMS").read_bytes()).hexdigest(),
            source=hashlib.sha256((p / "seal.json").read_bytes()).hexdigest(),
            start=start,
            end=io.steps,
            events=rec.events,
            checks=checkpoints,
            contacts=rec.contacts,
            diagnostics=rec.errors,
            ik_first_terminal_mm=err,
            seen=b.views.seen,
            start_head=first_head,
            shoulder=[joint0, float(io.d.joint("right_arm_1").qpos[0])],
            wrist_delta_mm=(io.read("right").xyz - start_xyz).tolist(),
        )
        if case == "carry":
            a = np.asarray(rec.rows)
            segments = offline.Segments()
            for row in a:
                segments.add(int(row[0]), row[1:4], row[4:7], row[7], *map(bool, row[8:12]))
            q = a[a[:, 0] > start]
            ref = a[np.argmax(a[:, 9])]
            drift = np.linalg.norm(q[:, 1:4] - q[:, 4:7] - ref[1:4] + ref[4:7], axis=1)
            result.update(
                final_drift_mm=float(drift[-1]),
                peak_drift_mm=float(drift.max()),
                grasp=offline.stages((int(r[0]), r[1:4], r[4:7], *r[7:12]) for r in a),
                segments=segments.rows,
                low_min=float(q[:, 7].min()),
                free=bool(q[:, 10].all()),
                opposed=bool(q[:, 9].all()),
                samples=np.c_[q[:, 0], q[:, 7], q[:, 14], drift][::300].round(3).tolist(),
            )
        else:
            assert io.steps > start and (
                b.views.seen or b.phase == "align" or session.end == "cannot_continue"
            )
        assert session.end != "completion_claim" and not b.evidence
        return result
    finally:
        io.camera.inbox.offer(None)
        io.camera.join()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=["carry", "release", "scan", "fault"])
    parser.add_argument("mode", choices=["vision", "fusion25"])
    args = parser.parse_args()
    print(json.dumps(branch(args.mode, args.case), indent=2))
