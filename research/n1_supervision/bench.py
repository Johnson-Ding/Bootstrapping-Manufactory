"""Serial development contrasts only. Test inputs are never imported by the runner."""

import json

import numpy as np

from goal_harness import norm
from pad_fixture import state
from servo import Abort, Limits, Servo
from station import Plant, pressure, sha


def trial(case, enabled, factor=3, miss=0):
    p = Plant("fusion25")
    result = dict(
        case=case,
        refine=enabled,
        factor=factor,
        extra_offset_y_mm=miss,
        grasp_bias_y_mm=2,
    )
    seat = []
    onset = changed = None

    def note(event, **kw):
        nonlocal changed
        if event == "refine" and changed is None and onset is not None:
            changed = p.ms
        if event == "refine" and kw["mode"] == "unload":
            result.setdefault("backoff_ms", p.ms)

    c = Servo(p, note, limits=Limits(factor))

    def obs():
        o = p.capture()
        if o.search.shoes:
            seat.extend(o.search.shoes)
        return o

    measured = False
    global_peak = 0.0
    controls = []

    def run(op, v, name="self", pts=None):
        nonlocal onset, global_peak
        c.begin(dict(op=op, hand="left", target=name, args=list(v)), pts or {})
        while True:
            p.step(c.tick())
            global_peak = max(global_peak, float(max(pressure(p.mode, p.d))))
            if measured:
                f = pressure(p.mode, p.d)[3:]
                peak = float(max(f))
                if peak > 0.09 and onset is None:
                    onset = p.ms
                for k, t in [
                    ("light_ms", 0.09),
                    ("old_contact_ms", 0.1),
                    ("contact_ms", 0.3),
                    ("over_4N_ms", 4),
                    ("over_12N_ms", 12),
                ]:
                    result[k] = result.get(k, 0) + int(peak > t)
                result["peak_N"] = max(result.get("peak_N", 0), peak)
                controls.append(p.d.ctrl.copy())
            c.guard()
            if p.ms % 200 == 0:
                obs()
            if c.near >= c.duration and c.idx == 10 and c.done(obs()):
                break

    def start():
        nonlocal measured
        measured = True
        result.update(start_hash=sha(state(p.m, p.d).tobytes()), start_ms=p.ms)
        c.refine = enabled

    def move(point, rot=(0, 0, 0), op="move"):
        run(op, [*(point - p.hands()["left"].xyz), *rot])

    try:
        motor = obs().search.motors[0]
        run("look", [0.5, 0.95])
        run("open", [])
        # Development stimulus parameterized by the observed part.
        for y in (-375, -85):
            move(motor + [-172, y, 325], [0, -0.2, 0.55])
        move(motor + [-12, 0, 155])
        move(motor + [-14, 2 + (miss if case == "grasp" else 0), 47])
        if case == "grasp":
            start()
        run("grip", [0.115], "motor", {"motor": motor})
        run("carry", [0, 0, 24, 9, 9, 9])
        result["lift_command_completed"] = True
        if case == "assembly":
            run("carry", [0, 0, 45, 9, 9, 9])
            dest = np.median(seat, 0)
            move(dest + [-24, -3, 94], [0, 0, -0.10], "carry")
            start()
            move(dest + [-24, -3 + miss, 47], [0, 0, -0.10], "insert")
            result["insertion_command_completed"] = True
        result["outcome"] = "servo_completed"
    except Abort as e:
        result["outcome"] = str(e)
        c.brake()
    if measured:
        result.update(
            end_ms=p.ms,
            controls=sha(np.asarray(controls).tobytes()),
            first_contact=onset,
            first_refine=changed,
            reaction_ms=changed - onset if changed is not None else None,
        )
        measured = False
    if case == "assembly" and "start_ms" in result:
        # Always measure what survives release, even if the approach was blocked.
        try:
            run("open", [])
            run("move", [0, 0, 70, 9, 9, 9])
            result["withdrawal"] = "completed"
        except Abort as e:
            result["withdrawal"] = str(e)
    result["whole_peak_N"] = global_peak
    if result["outcome"].startswith("overload"):
        before = pressure(p.mode, p.d).copy()
        t = p.ms
        result["cleared"] = c.unload(result["outcome"].split("_")[-1], lambda: None)
        result["unload_ms"] = p.ms - t
        result["dev_unload_N"] = [float(max(before)), float(max(pressure(p.mode, p.d)))]
    p.renderer.close()
    # Terminal measurement only, no values from this block go to any controller.
    d = p.d
    obj = d.body("gear_motor")
    dest = d.body("BH_f2")
    result["center_error_mm"] = float(norm(obj.xpos - dest.xpos) * 1000)
    result["angle_error_deg"] = float(
        np.degrees(
            np.arccos(
                np.clip(
                    (np.trace(obj.xmat.reshape(3, 3).T @ dest.xmat.reshape(3, 3)) - 1)
                    / 2,
                    -1,
                    1,
                )
            )
        )
    )
    result["lift_mm"] = float(obj.xpos[2] * 1000 - motor[2])
    result["trial_lift_ok"] = bool(
        case == "grasp"
        and result.get("lift_command_completed")
        and result["lift_mm"] > 15
    )
    result["aligned_after_withdrawal"] = bool(
        result.get("withdrawal") == "completed"
        and result["center_error_mm"] <= 1.5
        and result["angle_error_deg"] <= 3
    )
    return result


if __name__ == "__main__":
    for case, on, factor, miss in [
        ("grasp", False, 3, 0),
        ("grasp", True, 3, 0),
        ("grasp", True, 1, 0),
        ("assembly", False, 3, 1),
        ("assembly", True, 3, 1),
        ("grasp", True, 3, 13),
    ]:
        print(json.dumps(trial(case, on, factor, miss)), flush=True)
