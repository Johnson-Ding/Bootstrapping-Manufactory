"""Re-integrate sealed commands on a new model. Never import or invoke a policy to choose controls."""

import mujoco as mj
import numpy as np
from .protocol import episode, snapshot, plant, EXAM
from .protocol import STEPS, TASK


def score(folder, receipt):
    meta, events = episode.verified(folder, receipt)
    mode = meta["inputs"]["environment"].get("variant")
    if mode not in ("hold", "release") or episode.encode(meta) != snapshot(mode):
        raise ValueError("incorrect fixture or engine")
    if (
        len(events) != STEPS + 1
        or events[-1]["ms"] != STEPS
        or events[-1]["kind"] != "completed"
    ):
        raise ValueError("incomplete script")
    m, replay = plant()
    d = mj.MjData(m)
    d.qpos[:] = replay.qpos
    mj.mj_forward(m, d)
    target = m.geom("coupon").id
    fingers = {
        m.body("right_" + k + "_flex").id: i
        for i, k in enumerate(("f1", "f2", "thumb"))
    }

    def positions():
        return d.geom_xpos[target].copy() * 1000, d.site("right_tcp").xpos.copy() * 1000

    start, wrist = positions()

    def bottom():
        return d.geom_xpos[target, 2] * 1000 - 1000 * (
            abs(d.geom_xmat[target, 6:]) @ m.geom_size[target]
        )

    base = bottom()
    marks = dict(contact=None, grip=None, lift=None, hold=None, loss=None)
    pair = stable = 0
    force = np.zeros(6)
    for t, e in enumerate(events[:-1], 1):
        if e["event"] != "control" or e["ms"] != t:
            raise ValueError("unexpected event or timestamp")
        ctrl = np.asarray(e["ctrl"], float)
        q = np.asarray(e["qpos"], float)
        if (
            ctrl.shape != (14,)
            or not np.isfinite(ctrl).all()
            or np.any(ctrl < m.actuator_ctrlrange[:, 0])
            or np.any(ctrl > m.actuator_ctrlrange[:, 1])
        ):
            raise ValueError("invalid controls")
        replay.ctrl[:] = ctrl
        mj.mj_step(m, replay)
        if (
            q.shape != (m.nq,)
            or not np.isfinite(q).all()
            or not np.allclose(q, replay.qpos, rtol=0, atol=1e-9)
        ):
            raise ValueError(f"trajectory mismatch at {t} ms")
        # Recompute post-step contacts without mutating the next solver warm start.
        mj.mj_copyData(d, m, replay)
        mj.mj_forward(m, d)
        loads = np.zeros(3)
        support = False
        for i, c in enumerate(d.contact):
            if target not in c.geom:
                continue
            other = c.geom2 if c.geom1 == target else c.geom1
            mj.mj_contactForce(m, d, i, force)
            body = m.geom_bodyid[other]
            if body in fingers:
                loads[fingers[body]] += force[0]
            elif force[0] > 0.01:
                support = True
        if max(loads) > 0.01 and marks["contact"] is None:
            marks["contact"] = t
        opposed = min(loads[2], loads[0] + loads[1]) > EXAM["force_N"]
        pair = pair + 1 if opposed else 0
        grip = pair >= EXAM["grip_ms"]
        if grip and marks["grip"] is None:
            marks["grip"] = t
        obj, hand = positions()
        lifted = (
            grip
            and not support
            and min(bottom() - base, obj[2] - start[2], hand[2] - wrist[2])
            >= EXAM["lift_mm"]
            and np.linalg.norm((obj - start) - (hand - wrist)) <= EXAM["drift_mm"]
        )
        if lifted and marks["lift"] is None:
            marks["lift"] = t
        if marks["lift"] and not opposed and not marks["loss"]:
            marks["loss"] = t
        stable = stable + 1 if lifted else 0
        if stable >= EXAM["hold_ms"] and marks["hold"] is None:
            marks["hold"] = t
    passed = stable >= EXAM["hold_ms"] and not marks["loss"]
    reason = (
        "held_at_end"
        if passed
        else "lost_grip"
        if marks["loss"]
        else "insufficient_final_hold"
    )
    stage = next(
        (k for k in ("contact", "grip", "lift") if marks[k] is None),
        "complete" if passed else "hold",
    )
    return dict(
        task=TASK,
        passed=passed,
        stage=stage,
        reason=reason,
        elapsed_ms=STEPS,
        marks_ms=marks,
        final_hold_ms=stable,
        receipt=receipt,
    )
