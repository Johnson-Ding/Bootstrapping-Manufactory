"""Short contact experiment on copies of recorded pre-grasp states. No score."""

import argparse
import hashlib
import json

import numpy as np
from nail_model import FINGERS

from brain import Brain
from live import ROOT, Plant, load, mj, verify
from offline import Segments
from runtime import Session
from test_search import read_hands, render

PAIR = ROOT.parent / "n1_paircheck" / "runs_v32" / "pair01"


class Sampler:
    """Write-only from Plant. No recorded quantity becomes a policy input."""

    def __init__(self, m):
        self.events = []
        self.rows = []
        self.m = m
        self.names = []
        for b in m.geom_bodyid:
            weld = m.body(m.body_weldid[b]).name
            self.names.append(weld if weld in FINGERS else m.body(b).name)
        self.target = m.body("scraper").id
        self.ids = np.where(
            (m.geom_bodyid == self.target) & ((m.geom_contype | m.geom_conaffinity) != 0)
        )[0]
        self.center, self.ext = m.geom_aabb[self.ids, :3], m.geom_aabb[self.ids, 3:]

    def note(self, t, event, **kw):
        if event == "decision":
            self.events.append([t, kw["phase"]])
        if event == "return":
            self.events[-1].extend((t, kw["reason"]))

    def append(self, d):
        m = self.m
        names = ["right_" + f for f in ("f1", "f2", "thumb")]
        forces = {}
        buf = np.zeros(6)
        hook = 0.0
        for j, c in enumerate(d.contact):
            x, y = (self.names[g] for g in c.geom)
            if "scraper" not in (x, y):
                continue
            other = y if x == "scraper" else x
            mj.mj_contactForce(m, d, j, buf)
            forces[other] = forces.get(other, 0.0) + float(buf[0])
            if {m.geom(k).name for k in c.geom} == {"return_lip", "rest1"}:
                hook += buf[0]
        axis = d.geom_xmat[self.ids, 6:9]
        low = float(
            (d.geom_xpos[self.ids, 2] + (axis * self.center - abs(axis) * self.ext).sum(1)).min()
            * 1000
        )
        f1, f2, thumb = (forces.get(k, 0) for k in names)
        obj = d.xpos[self.target] * 1000
        tcp = d.site("right_tcp").xpos * 1000
        self.rows.append(
            [
                round(d.time * 1000),
                *obj,
                *tcp,
                low,
                max(f1, f2, thumb) > 0.01,
                thumb > 0.1 and f1 + f2 > 0.1,
                not any(v > 0.01 for k, v in forces.items() if k not in names),
                forces.get("world", 0) > 0.01,
                hook,
                d.geom("return_lip").xpos[2] * 1000,
                np.degrees(np.arcsin(d.body("scraper").xmat[6])),
            ]
        )

    def summary(self):
        a = np.array(self.rows)
        t = a[:, 0].astype(int)
        paired = a[:, 9].astype(bool)
        free = a[:, 10].astype(bool)
        touch = a[:, 8].astype(bool)
        result = {
            "diagnostic_only": True,
            "events": self.events,
            "contact_ms": int(t[touch][0]) if touch.any() else None,
            "end_ms": int(t[-1]),
        }
        if not paired.any():
            return result
        base = paired.argmax()
        delta = a - a[base]
        slip = np.linalg.norm(delta[:, 1:4] - delta[:, 4:7], axis=1)

        def spans(mask):
            x = np.diff(np.r_[False, mask, False].astype(int))
            return [
                (int(t[i]), int(t[j - 1]))
                for i, j in zip(np.where(x == 1)[0], np.where(x == -1)[0])
            ]

        def longest(mask):
            return max([y - x + 1 for x, y in spans(mask)], default=0)

        def when(phase):
            return next((row[0] for row in self.events if row[1] == phase), int(t[-1]) + 1)

        release = when("reopen")
        retreat = when("disengage")
        if retreat > t[-1]:
            retreat = when("retreat")
        extraction = paired & (t < min(release, when("reseat")))
        if not extraction.any():
            extraction = paired
        log = Segments()
        for row in a:
            log.add(int(row[0]), row[1:4], row[4:7], row[7], *map(bool, row[8:12]))
        idx = np.argmax(np.where(extraction, delta[:, 7], -np.inf))
        result.update(
            opp_start=int(t[base]),
            opposed_ms=longest(paired),
            free_opposed_ms=longest(extraction & free),
            first_free_100ms=next((l for l, r in spans(free & extraction) if r - l >= 99), None),
            peak_low_mm=round(float(delta[idx, 7]), 3),
            drift_at_peak_mm=round(float(slip[idx]), 3),
            peak_drift_mm=round(float(slip[extraction].max()), 3),
            peak_hook_rise_mm=round(float(delta[extraction, 13].max()), 3),
            peak_nosedown_deg=round(float(-delta[extraction, 14].min()), 3),
            lip_rest_before_reseat_N=round(float(a[t < when("reseat"), 12].max(initial=0)), 3),
            lip_rest_during_retreat_N=round(float(a[t >= retreat, 12].max(initial=0)), 3)
            if retreat <= t[-1]
            else None,
            lip_rest_before_release_N=round(float(a[t < release, 12].max(initial=0)), 3),
            lip_rest_after_release_N=round(float(a[t >= release, 12].max(initial=0)), 3),
            retreat_tool_contact_ms=int(np.count_nonzero((t > retreat) & touch))
            if retreat <= t[-1]
            else None,
            phases=[s for s in log.rows if s["grip"]],
        )
        return result


class Synchronized(Plant):
    # Make camera completion deterministic only in the contact fixture.
    def capture(self):
        super().capture()
        while self.latest is None or self.latest.ms != self.steps:
            if self.fault:
                raise self.fault
            self.wait()


def check(mode, intervene=False, async_camera=False):
    folder = PAIR / mode
    for name, h in json.loads((folder / "seal.json").read_text()).items():
        assert hashlib.sha256((folder / name).read_bytes()).hexdigest() == h
    events = list(map(json.loads, (folder / "events.jsonl").read_text().splitlines()))
    assert events[0]["mode"] == mode and events[0]["seed"] == 0
    obs = {e["ms"]: e for e in events if e["event"] == "observe"}
    start = next(e["ms"] for e in events if e.get("phase") == "approach")
    align = next(e["ms"] for e in events if e.get("phase") == "align")
    m = load()
    rows = np.memmap(folder / "states.bin", "<f8", "r", shape=(events[-1]["ms"], m.nq + m.nu))
    rec = Sampler(m)
    adapter = Plant if async_camera else Synchronized
    plant = adapter(m, rec, mode, verify(mode, 0))
    # Restore velocities, warm starts, passive state and controller history
    # by replaying exactly the saved prefix up to the approach boundary.
    net = {e["ms"]: e for e in events if e["event"] == "net" and e["ms"] < start}
    warm = set(sorted(net)[-9:])
    for i, row in enumerate(rows[:start]):
        if i in warm:
            np.testing.assert_allclose(net[i]["load"], plant.channels()[:3])
            plant.net.buf.append(np.r_[plant.d.qpos[:33], plant.channels()].astype("f"))
        plant.d.ctrl[:] = row[m.nq :]
        mj.mj_step(m, plant.d)
        assert np.array_equal(row[: m.nq], plant.d.qpos)
    plant.steps = start
    brain = Brain()
    plant.camera.start()
    try:
        times = sorted(
            {0, align}
            | {e["image"] for e in events if e["event"] == "check" and e["image"] < align}
        )
        for t in times:
            o = render(
                plant.camera,
                t,
                rows[t - 1, : m.nq] if t else m.key("home").qpos,
                read_hands(obs[t]) if t in obs else {},
            )
            if t == 0:
                scan = brain.decide(o, None)
            elif t < align:
                brain.monitor(o, scan)
            else:
                action = brain.decide(o, "achieved")
        assert action.phase == "align"
        old = next(e["goal"] for e in events if e.get("phase") == "align")
        np.testing.assert_allclose(action.goal.xyz, old["xyz"])
        plant.capture()
        while plant.latest is None or plant.latest.ms != start:
            if plant.fault:
                raise plant.fault
            plant.wait()
        assert plant.latest.digest == obs[start]["observation"]["digest"]
        session = Session(plant, rec, brain)
        session.last = "achieved"
        # Diagnostic scope only. Stop before any carry or second pick.
        trigger = None
        while not session.end and plant.steps - start < 25000:
            session.tick()
            if intervene and trigger is None and session.move and session.move.phase == "steady":
                trigger = plant.steps
                session.finish("replan")
                continue
            if session.move and session.move.phase in ("preinsert", "scan", "align"):
                break
            if session.move is None and brain.phase == "retreat":
                break
        return dict(
            inject_replan_ms=trigger,
            async_camera=async_camera,
            pregrasp_ms=start,
            frozen_sha256=hashlib.sha256((ROOT / "SHA256SUMS").read_bytes()).hexdigest(),
            source_seal_sha256=hashlib.sha256((folder / "seal.json").read_bytes()).hexdigest(),
            **rec.summary(),
        )
    finally:
        plant.camera.inbox.offer(None)
        plant.camera.join()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--interrupt", action="store_true")
    parser.add_argument("--async-camera", action="store_true")
    options = parser.parse_args()
    for mode in ("vision", "fusion25"):
        print(json.dumps(dict(mode=mode, **check(mode, options.interrupt, options.async_camera))))
