"""Read-only sealed replay. The examiner and its conditional welds live on a copy."""

import copy
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
from core import digest, js, publish
from grasp import stages
from nail_model import FINGERS, load, mj, stamp

sys.path.insert(0, os.environ["R"])
from experiments import bh03_maker_audit as judge
from experiments.bh03_open_exam import Exam


class Segments:
    """Independent contact-to-release records. No sticky first-drop flag."""

    def __init__(self):
        self.rows = []
        self.current = None
        self.pair = 0

    def add(self, t, obj, hand, low, contact, opposed, free, supported):
        if contact and (self.current is None or self.current["released"] is not None and opposed):
            self.current = {
                "start": t,
                "contact": t,
                "grip": None,
                "lift": None,
                "hold": None,
                "carry": None,
                "released": None,
                "drop": None,
                "place": None,
            }
            self.rows.append(self.current)
            self.pair = self.stable = self.rest = 0
        a = self.current
        if a is None:
            return
        a["end"] = t
        if opposed:
            if not self.pair:
                self.ref = hand.copy()
                self.base = obj.copy()
                self.low = low
            self.pair += 1
            if self.pair == 100:
                a["grip"] = t
            lifted = (
                self.pair >= 100
                and free
                and low - self.low >= 15
                and obj[2] - self.base[2] >= 15
                and hand[2] - self.ref[2] >= 15
                and np.linalg.norm(obj - self.base - (hand - self.ref)) <= 8
            )
            self.stable = self.stable + 1 if lifted else 0
            if lifted and a["lift"] is None:
                a["lift"] = t
            if self.stable >= 500:
                a["hold"] = a["hold"] or t
                if np.linalg.norm((obj - self.base)[:2]) >= 30:
                    a["carry"] = a["carry"] or t
            return
        if self.pair:
            a["released"] = t
            if a["lift"] and not supported:
                a["drop"] = t
            self.pair = 0
        if a["carry"] and not contact and supported and a["drop"] is None:
            if self.rest == 0:
                self.placed = obj.copy()
            self.rest = self.rest + 1 if np.linalg.norm(self.placed - obj) < 2 else 0
            if self.rest >= 300:
                a["place"] = t
                self.current = None
        else:
            self.rest = 0
            if not contact and (not a["carry"] or a["drop"]):
                self.current = None


def verify(p):
    seal = json.loads((p / "seal.json").read_text())
    for name in ("events.jsonl", "states.bin", "freeze.json"):
        with (p / name).open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != seal[name]:
                raise ValueError("invalid seal: " + name)
    if 'pad_install.npz' in seal and digest(p/'pad_install.npz')!=seal['pad_install.npz']:
        raise ValueError('fixture seal')
    proto = json.loads((p / "freeze.json").read_text())
    if any(digest(Path(path)) != h for path, h in proto["files"].items()):
        raise ValueError("frozen dependency mismatch")
    with (p / "events.jsonl").open() as stream:
        events = [
            r
            for r in map(json.loads, stream)
            if r["event"] in ("decision", "return", "request", "end", "invalid", "closed", "reject", "program_install")
        ]
    if (
        len(events) < 2
        or [r["event"] for r in events[-2:]] != ["end", "closed"]
        or any(r["event"] == "invalid" for r in events)
    ):
        raise ValueError("invalid or incomplete episode")
    return proto, events


def replay(p, work):
    proto, ev = verify(p)
    fixtures=[e for e in ev if e['event']=='program_install']
    packet=None
    if fixtures:
        if len(fixtures)!=1 or proto.get('pad_install')!='program' or 'pad_install.npz' not in json.loads((p/'seal.json').read_text()):
            raise ValueError('unexpected fixture')
        packet=np.load(p/'pad_install.npz')
    m = load()
    if stamp(m) != proto["model"]:
        raise ValueError("model mismatch")
    n = ev[-1]["ms"]
    if (p / "states.bin").stat().st_size != n * (m.nq + m.nu) * 8:
        raise ValueError("trace length")
    data = np.memmap(p / "states.bin", dtype="<f8", mode="r", shape=(n, m.nq + m.nu)) if n else []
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
    ids = np.where((m.geom_bodyid == target) & ((m.geom_contype | m.geom_conaffinity) != 0))[0]
    center, ext = m.geom_aabb[ids, :3], m.geom_aabb[ids, 3:]
    segments = {s: Segments() for s in ("left", "right")}
    # Keep the frozen whole-episode predicate separately. Its lift baseline
    # is Home, whereas each regrasp starts at the new local support height.
    old = {
        s: np.memmap(work / (s + ".rows"), mode="w+", shape=(n, 11), dtype="<f8") if n else []
        for s in segments
    }
    buf = np.zeros(6)
    divergence = None
    first_q_delta = None
    connections = {}
    diff = peak = 0.0
    run = work / "runs" / "n1"
    run.mkdir(parents=True)
    (work / "reviews").symlink_to(Path("n1/reviews").resolve())
    trace = np.lib.format.open_memmap(
        run / "trace.npy", mode="w+", dtype="<f8", shape=((n + 9) // 10, m.nq + 7)
    )
    for t, row in enumerate(data, 1):
        d = actual
        if packet is not None and t-1==fixtures[0]['ms']:
            from pad_fixture import replay as apply_fixture
            if apply_fixture(m,d,packet)!=fixtures[0]['fixture']:raise ValueError('fixture mismatch')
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
        low = float((d.geom_xpos[ids, 2] + (axis * center - abs(axis) * ext).sum(1)).min() * 1000)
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
        if divergence is not None:
            if first_q_delta is None and not np.array_equal(d.qpos,jd.qpos):
                first_q_delta=t
            # Kinematics refer to the position before integration. These
            # timestamps follow the same convention as Exam.update.
            for eq in np.flatnonzero(jd.eq_active != d.eq_active):
                k=private.equality(int(eq)).name
                parent,child=int(private.eq_obj1id[eq]),int(private.eq_obj2id[eq])
                def relative(state):
                    frame=state.xmat[parent].reshape(3,3).T
                    return frame@(state.xpos[child]-state.xpos[parent])*1000,frame@state.xmat[child].reshape(3,3)
                x,R=relative(d)
                y,S=relative(jd)
                if k not in connections:
                    connections[k]=dict(active_ms=t,reference_mm=y,reference_R=S,
                        first_pose_difference_ms=None,max_position_difference_mm=0.,
                        max_angle_difference_deg=0.,last_mm={})
                item=connections[k]
                error=float(np.linalg.norm(x-y))
                angle=float(np.degrees(np.arccos(np.clip((np.trace(S.T@R)-1)/2,-1,1))))
                if item['first_pose_difference_ms'] is None and (not np.array_equal(x,y) or not np.array_equal(R,S)):
                    item['first_pose_difference_ms']=t-1
                item['max_position_difference_mm']=max(item['max_position_difference_mm'],error)
                item['max_angle_difference_deg']=max(item['max_angle_difference_deg'],angle)
                item['last_mm']=dict(recorded_drift=np.linalg.norm(x-item['reference_mm']),exam_drift=np.linalg.norm(y-item['reference_mm']))
    trace.flush()
    decisions = [x for x in ev if x["event"] == "decision"]
    ends = {x["seq"]: x for x in ev if x["event"] == "return"}
    actions = []
    for x in decisions:
        y = ends[x["seq"]]
        frame = run / f"frame_{x['seq']:06d}"
        frame.mkdir()
        np.savez(
            frame / "transition.npz",
            action=js(x["goal"]),
            source=x["seq"] - 1,
            ctrl=data[x["ms"] : y["ms"], m.nq :] if n else np.empty((0, m.nu)),
        )
        actions.append(
            {
                "start": x["ms"],
                "end": y["ms"],
                "stage": x.get("stage"),
                "phase": x.get("phase"),
                "reason": y["reason"],
            }
        )
    publish(run / "freeze.json", proto)
    publish(run / "events.json", decisions + [{"t": n / 1000, "event": "end", "frozen": True}])
    (run / "fastening.jsonl").write_text("".join(js(x) + "\n" for x in marks))
    previous = judge.CASE
    try:
        judge.CASE = work
        strict = judge.audit("n1", write=False)
    finally:
        judge.CASE = previous
    physical = (
        None
        if divergence
        else all(v for k, v in strict["checks"].items() if k not in ("opened", "closed"))
    )
    original = {
        s: stages((i, x[:3], x[3:6], *x[6:]) for i, x in enumerate(a, 1)) for s, a in old.items()
    }
    return {
        "program_install": fixtures,
        "grasp": original,
        "ms": n,
        "end": ev[-2]["reason"],
        "requests": [x for x in ev if x["event"] == "request"],
        "segments": {k: v.rows for k, v in segments.items()},
        "actions": actions,
        "strict": strict,
        "physical": physical,
        "lock_divergence_ms": divergence,
        "first_q_difference_ms": first_q_delta,
        "connection_motion": connections,
        "marks": marks,
        "replay_error": diff,
        "peak_N": peak,
        "unverified_claim": ev[-2]["reason"] == "completion_claim" and not physical,
    }


def audit(path):
    with tempfile.TemporaryDirectory() as tmp:
        return replay(path, Path(tmp))


if __name__ == "__main__":
    print(js(audit(Path(os.environ["N1_CWD"]) / sys.argv[1])))
