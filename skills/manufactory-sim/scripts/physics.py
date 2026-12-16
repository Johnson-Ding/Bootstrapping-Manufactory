"""Compile local MJCF, audit the starting pose and evaluate explicit experiment windows."""

from __future__ import annotations

import csv, json
import math
import xml.etree.ElementTree as ET
from datetime import UTC, datetime
from pathlib import Path

import mujoco as mj
import numpy as np
from intake import read_json, write_json


def require(condition, message):
    if not condition:
        raise ValueError(message)


def local_file(case, name, prefix):
    path = Path(name)
    require(
        not path.is_absolute()
        and ".." not in path.parts
        and path.parts[:1] == (prefix,)
        and "\\" not in name,
        f"Expected a relative file inside {prefix}/",
    )
    full = (case / path).resolve(strict=True)
    require(
        full.is_relative_to(case.resolve()) and full.is_file(), f"Invalid file {name}"
    )
    return full


def named(get, name):
    try:
        return get(name)
    except (KeyError, IndexError) as exc:
        raise ValueError(f"Unknown model element {name}") from exc


def fields(values, key, nonempty=True):
    require(
        isinstance(values, list) and (values or not nonempty),
        f"Expected list for {key}",
    )
    for v in values:
        require(isinstance(v, str) and v.strip(), f"Empty value in {key}")


def load_case(case):
    spec = read_json(case / "spec.json")
    sources = read_json(case / "sources.json")
    refs = {"brief", "estimate"}
    for source in sources:
        for frame in source["frames"]:
            local_file(case, frame["file"], "media")
            require(frame["id"] not in refs, "Duplicate frame ID")
            refs.add(frame["id"])
    fields([spec["title"], spec["goal"]], "title and goal")
    for key in ("acceptance", "questions", "assumptions"):
        fields(spec[key], key, key == "acceptance")
    xml = (case / "scene.xml").read_text(encoding="utf-8")
    require("<!DOCTYPE" not in xml.upper(), "External document types are unsupported")
    root = ET.fromstring(xml)
    require(root.tag == "mujoco", "Use MJCF")
    for node in root.iter():
        require(
            node.tag not in {"include", "extension", "plugin", "model"},
            "Flatten includes and remove plugin dependencies before reviewing",
        )
        require(
            not ({"assetdir", "meshdir", "texturedir"} & node.attrib.keys()),
            "Reference resources directly as assets/<file>",
        )
        if "file" in node.attrib:
            local_file(case, node.get("file"), "assets")
    model = mj.MjModel.from_xml_path(str(case / "scene.xml"))
    require(
        0.00001 <= model.opt.timestep <= 0.02, "Review expects timestep 0.00001–0.02 s"
    )
    for group, prop, resolver in (
        ("views", "camera", model.camera),
        ("objects", "body", model.body),
    ):
        group_rows = spec[group]
        require(
            group_rows and len({r[prop] for r in group_rows}) == len(group_rows),
            f"Add distinct {group}",
        )
        for row in group_rows:
            fields([row[prop], row["label"]], group)
            named(resolver, row[prop])
    for obj in spec["objects"]:
        fields([obj["note"]], "object note")
        if "fixed" in obj:
            require(type(obj["fixed"]) is bool, "fixed must be true or false")
        fields(obj["refs"], "references")
        require(set(obj["refs"]) <= refs, f"Unknown evidence in {obj['body']}")
    if sources:
        used = {ref for obj in spec["objects"] for ref in obj["refs"]}
        require(
            used - {"brief", "estimate"},
            "Cite at least one inspected frame in objects[].refs",
        )
    if "trial" in spec:
        validate_trial(model, spec["trial"])
    return spec, sources, model


def reset(model):
    data = mj.MjData(model)
    home = mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY, "home")
    if home >= 0:
        mj.mj_resetDataKeyframe(model, data, home)
        data.time = 0
    mj.mj_forward(model, data)
    return data


def healthy(data):
    return (
        np.isfinite(data.qpos).all()
        and np.isfinite(data.qvel).all()
        and not any(w.number for w in data.warning)
    )


def audit(model, spec):
    data = reset(model)
    base = data.xpos.copy()
    peak = np.zeros(model.nbody)
    contacts = []
    errors = []
    depth = 0.0
    steps = math.ceil(0.35 / model.opt.timestep)
    for tick in range(steps + 1):
        if tick:
            mj.mj_step(model, data)
        if not healthy(data):
            errors.append("MuJoCo 检测到不稳定状态或求解器警告。")
            break
        peak = np.maximum(peak, np.linalg.norm(data.xpos - base, axis=1))
        for c in data.contact:
            depth = max(depth, -float(c.dist))
            if tick == 0 and len(contacts) < 16:
                names = [model.geom(g).name or f"geom {g}" for g in c.geom]
                contacts.append([*names, round(float(c.dist) * 1000, 3)])
    if depth > 0.002:
        errors.append("初始静置时穿透超过 2 mm，请核对碰撞面。")
    if peak.max() > 0.01:
        i = int(peak.argmax())
        errors.append(
            f"静置时 {model.body(i).name or i} 移动超过 10 mm，请核对支撑或初始控制。"
        )
    bodies = []
    for o in spec["objects"]:
        i = model.body(o["body"]).id
        fixed = int(model.body_weldid[i]) == 0 and int(model.body_mocapid[i]) < 0
        if o.get("fixed") is True and not fixed:
            errors.append(o["label"] + " 有可动自由度，与固定要求不符。")
        if o.get("fixed") is False and fixed:
            errors.append(o["label"] + " 被固定，与可动要求不符。")
        bodies.append(
            dict(
                **o,
                welded=fixed,
                xyz=(base[i] * 1000).round(2).tolist(),
                drift_mm=round(float(peak[i]) * 1000, 4),
            )
        )
    return {
        "errors": errors,
        "bodies": bodies,
        "timestep": float(model.opt.timestep),
        "probe_s": round(data.time, 5),
        "peak_mm": round(float(peak.max()) * 1000, 4),
        "depth_mm": round(depth * 1000, 4),
        "contacts": contacts,
        "nq": model.nq,
        "dof": model.nv,
        "actuators": model.nu,
        "sensors": model.nsensor,
        "gravity": model.opt.gravity.tolist(),
        "version": mj.__version__,
    }


def capture(model, spec, out):
    from PIL import Image

    data = reset(model)
    width, height = 1120, 700
    model.vis.global_.offwidth = width
    model.vis.global_.offheight = height
    views = []
    option = mj.MjvOption()
    option.geomgroup[4] = 1
    option.sitegroup[:] = 0
    with mj.Renderer(model, height=height, width=width) as renderer:
        for index, view in enumerate(spec["views"]):
            name = view["camera"]
            renderer.update_scene(data, camera=name, scene_option=option)
            pixels = renderer.render()
            require(pixels.std(axis=(0, 1)).mean() > 1, f"Empty view {name}")
            filename = f"view-{index + 1:02d}.png"
            Image.fromarray(pixels).save(out / filename)
            cam = model.camera(name)
            parent = model.body(int(cam.bodyid[0])).name or "world"
            views.append(dict(**view, image=filename, parent=parent))
    return views


def number(x):
    return type(x) in (float, int) and math.isfinite(x)


def validate_trial(model, plan):
    duration = plan["duration_s"]
    require(number(duration) and 0 < duration <= 300, "Trial must last 0–300 s")
    require(plan["checks"], "Supply measurable checks")
    prev = -1
    for event in plan["commands"]:
        t = event["at_s"]
        require(
            number(t) and prev < t < duration and t >= 0,
            "Commands must be ordered and in range",
        )
        prev = t
        for name, value in event["ctrl"].items():
            a = named(model.actuator, name)
            low, high = a.ctrlrange
            require(
                number(value) and (not a.ctrllimited[0] or low <= value <= high),
                f"Bad control for {name}",
            )
    labels = set()
    for c in plan["checks"]:
        label = c["label"]
        fields([label], "check label")
        require(label not in labels, "Use distinct check labels")
        labels.add(label)
        lo, hi = c["window_s"]
        require(
            number(lo)
            and number(hi)
            and 0 <= lo < hi <= duration
            and hi - lo >= model.opt.timestep,
            "Check needs at least one simulation tick in range",
        )
        require(
            any(k in c for k in ("min", "max", "max_span")), f"No bound for {label}"
        )
        for k in ("min", "max", "max_span"):
            require(k not in c or number(c[k]), f"Bad bound for {label}")
        require(c.get("max_span", 0) >= 0, "max_span must be non-negative")
        require(
            c.get("min", -math.inf) <= c.get("max", math.inf), "min cannot exceed max"
        )
        if c["metric"] in ("x", "y", "z"):
            named(model.body, c["target"])
        elif c["metric"] == "sensor":
            require(named(model.sensor, c["target"]).dim[0] == 1, "Use a scalar sensor")
        elif c["metric"] == "joint":
            require(
                int(named(model.joint, c["target"]).type[0])
                in (mj.mjtJoint.mjJNT_SLIDE, mj.mjtJoint.mjJNT_HINGE),
                "Use a scalar joint",
            )
        else:
            raise ValueError(f"Unknown metric in {label}")


def sample(data, c):
    key, name = c["metric"], c["target"]
    if key == "sensor":
        return float(data.sensor(name).data[0])
    if key == "joint":
        return float(data.joint(name).qpos[0])
    return float(data.body(name).xpos["xyz".index(key)])


def trial(model, plan, case, revision, *, report=False):
    """Run the declared control schedule only. Never write object poses."""
    out = case / "runs" / datetime.now(UTC).strftime("%Y%m%dT%H%M%S%fZ")
    out.mkdir(parents=True)
    data = reset(model)
    checks = plan["checks"]
    values = [[] for _ in checks]
    commands = iter(plan["commands"])
    event = next(commands, None)
    failure = None
    timestep = model.opt.timestep
    with (out / "trace.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(
            ["time_s", "ncon"]
            + [f"check_{i + 1}" for i in range(len(checks))]
            + [f"qpos_{i}" for i in range(model.nq)]
            + [f"ctrl_{i}" for i in range(model.nu)]
        )
        for i in range(math.ceil(plan["duration_s"] / timestep) + 1):
            t = round(i * timestep, 12)
            while event and event["at_s"] <= t:
                for name, u in event["ctrl"].items():
                    data.actuator(name).ctrl[0] = u
                event = next(commands, None)
            mj.mj_forward(model, data)
            if not healthy(data) or abs(data.time - t) > 1e-6:
                failure = f"Unstable simulation at tick {i}"
                break
            readings = [sample(data, c) for c in checks]
            if not all(map(math.isfinite, readings)):
                failure = f"Non-finite reading at tick {i}"
                break
            w.writerow([t, data.ncon, *readings, *data.qpos, *data.ctrl])
            for j, c in enumerate(checks):
                start, stop = c["window_s"]
                if start <= t <= stop:
                    values[j].append(readings[j])
            if t < plan["duration_s"]:
                mj.mj_step(model, data)
    results = []
    for c, v in zip(checks, values, strict=True):
        low, high = (min(v), max(v)) if v else (None, None)
        ok = bool(
            v
            and not failure
            and low >= c.get("min", -math.inf)
            and high <= c.get("max", math.inf)
            and high - low <= c.get("max_span", math.inf)
        )
        results.append(
            {"check": c, "samples": len(v), "low": low, "high": high, "passed": ok}
        )
    success = not failure and all(r["passed"] for r in results)
    failed = next((r["check"]["label"] for r in results if not r["passed"]), None)
    result = dict(
        revision=revision,
        passed=success,
        failure=failure,
        reason=failure or failed or "completed",
        stage=failed or "complete",
        observed_s=float(data.time),
        checks=results,
        engine=mj.__version__,
        successes=int(success),
        rounds=1,
    )
    if report:
        write_json(out / "result.json", result)
    print(json.dumps(result))
    return success
