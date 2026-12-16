"""Build a fixture layout, attach a compatible tool and bind a separate task."""

import math, re, xml.etree.ElementTree as ET
import mujoco as mj
from intake import ROOT
from physics import require

EXAMPLES = ROOT / "examples/line"


def fields(row, *keys):
    require(type(row) == dict and set(row) == set(keys), f"Expected {keys}")


def number(x, lo, hi):
    require(
        type(x) in (int, float) and math.isfinite(x) and lo <= x <= hi,
        f"Expected number in [{lo}, {hi}]",
    )
    return x


def millisecond(x):
    require(type(x) == int, "Use integer milliseconds")
    return number(x, 1, 30000)


def name(x):
    require(
        isinstance(x, str) and re.fullmatch("[A-Za-z][A-Za-z0-9_-]{0,47}", x),
        "Invalid name",
    )
    return x


def validate(device, task):
    if device == {"interface": "none"}:
        require(task is None, "Fixtures only. Remove task or attach a slide")
        return
    fields(
        device,
        "interface",
        "joint",
        "sensor",
        "tool",
        "stroke_mm",
        "mass_kg",
        "kp",
        "kv",
    )
    require(
        (device["interface"], device["joint"], device["sensor"])
        == ("linear-x", "travel", "encoder"),
        "Expected linear-x / travel / encoder",
    )
    require(device["tool"] in ("pallet", "gauge"), "Unsupported tool")
    limit = number(device["stroke_mm"], 50, 500)
    for k, lo, hi in [("mass_kg", 0.1, 10), ("kp", 10, 2000), ("kv", 1, 150)]:
        number(device[k], lo, hi)
    if task is None:
        return
    fields(task, "object", "budget_ms", "steps")
    require(
        task["object"] == "carriage"
        and isinstance(task["steps"], list)
        and 1 <= len(task["steps"]) <= 32,
        "Expected 1–32 carriage operations",
    )
    budget = millisecond(task["budget_ms"])
    for op in task["steps"]:
        fields(
            op,
            "operation",
            "command_mm",
            "target_mm",
            "tolerance_mm",
            "hold_ms",
            "duration_ms",
        )
        name(op["operation"])
        for key in ("command_mm", "target_mm"):
            number(op[key], 0, limit)
        number(op["tolerance_mm"], 0.001, limit / 2)
        require(
            millisecond(op["hold_ms"]) <= millisecond(op["duration_ms"]),
            "Hold exceeds stage",
        )
        budget -= op["duration_ms"]
    require(budget >= 0, "Schedule exceeds budget")


def interface(m, d):
    if d["interface"] == "none":
        require(m.nu == m.njnt == m.nsensor == 0, "Unexpected moving device")
        return
    require(
        m.nu == m.njnt == m.nsensor == m.nq == m.nv == 1,
        "Expected a single controlled axis",
    )
    j = m.joint(d["joint"])
    a = m.actuator("drive")
    s = m.sensor(d["sensor"])
    require(
        j.type[0] == mj.mjtJoint.mjJNT_SLIDE
        and j.bodyid[0] == m.body("carriage").id
        and tuple(j.axis) == (1, 0, 0)
        and j.limited[0]
        and tuple(j.range) == (0, d["stroke_mm"] / 1000),
        "Wrong slide or travel",
    )
    require(
        a.trnid[0] == j.id
        and a.trntype[0] == mj.mjtTrn.mjTRN_JOINT
        and a.ctrllimited[0]
        and tuple(a.ctrlrange) == tuple(j.range),
        "Check actuator binding",
    )
    require(
        s.type[0] == mj.mjtSensor.mjSENS_JOINTPOS
        and s.objid[0] == j.id
        and s.dim[0] == 1,
        "Check encoder binding",
    )


def compile_line(layout, device, task):
    validate(device, task)
    fields(
        layout, "title", "units", "known", "estimates", "questions", "mount", "fixtures"
    )
    factor = {"m": 1, "mm": 0.001, "cm": 0.01}[layout["units"]]

    def vec(a, lo=-10):
        require(type(a) == list and len(a) == 3, "Expected xyz triple")
        return [number(x, lo / factor, 10 / factor) * factor for x in a]

    def text(a):
        return " ".join(map(str, a))

    root = ET.Element("mujoco", model="Indexing line")
    add = ET.SubElement
    add(root, "option", timestep=".001", integrator="implicitfast")
    visual = add(root, "visual")
    add(
        visual,
        "headlight",
        ambient=".45 .45 .45",
        diffuse=".72 .72 .72",
        specular=".18 .18 .18",
    )
    world = add(root, "worldbody")
    add(world, "light", pos="0 -1 3", dir="0 .3 -1")
    add(world, "geom", type="plane", size="3 3 .1", rgba=".14 .17 .21 1")
    mount = vec(layout["mount"])
    objects = []
    for field in ("known", "estimates", "questions"):
        require(
            type(layout[field]) == list
            and all(isinstance(v, str) and v.strip() for v in layout[field]),
            "Use explicit evidence lists",
        )
    require(layout["known"] or layout["estimates"], "Record a scale basis")
    require(1 <= len(layout["fixtures"]) <= 60, "Use 1–60 fixtures")

    def box(b, p, size, color, mass=None):
        g = add(
            b,
            "geom",
            type="box",
            pos=text(p),
            size=text([v / 2 for v in size]),
            rgba=color + " 1",
        )
        if mass is not None:
            g.set("mass", str(mass))

    for i, row in enumerate(layout["fixtures"]):
        fields(row, "name", "center", "size", "refs")
        key = name(row["name"])
        require(key not in ("carriage", "rail", "world"), "Reserved name")
        b = add(world, "body", name=key, pos=text(vec(row["center"])))
        box(
            b,
            [0, 0, 0],
            vec(row["size"], 0.001),
            ".22 .3 .32"
            if key.startswith("support_")
            else [".23 .37 .42", ".17 .25 .3", ".84 .63 .17", ".34 .6 .58"][i % 4],
        )
        objects.append(
            dict(
                body=key,
                label=key,
                refs=row["refs"],
                fixed=True,
                note=f"{row['size']} {layout['units']}",
            )
        )
    if device["interface"] != "none":
        rail = add(world, "body", name="rail", pos=text(mount))
        box(rail, [0, 0, 0.022], [0.66, 0.175, 0.044], ".12 .16 .2")
        for y in [-0.055, 0.055]:
            box(rail, [0, y, 0.05], [0.64, 0.018, 0.012], ".69 .74 .77")
        for i in range(11):
            box(
                rail,
                [-0.25 + 0.05 * i, -0.08, 0.045],
                [0.003, 0.014, 0.002],
                ".95 .72 .17",
            )
        b = add(rail, "body", name="carriage", pos="-.25 0 .077")
        span = f"0 {device['stroke_mm'] / 1000}"
        add(
            b,
            "joint",
            name="travel",
            type="slide",
            axis="1 0 0",
            limited="true",
            range=span,
            damping="1",
        )
        box(b, [0, 0, 0], [0.106, 0.16, 0.04], ".97 .39 .055", device["mass_kg"])
        if device["tool"] == "gauge":
            box(b, [0, 0, 0.058], [0.035, 0.055, 0.076], ".16 .6 .6", 0.21)
        else:
            box(b, [0, 0, 0.03], [0.088, 0.108, 0.02], ".73 .82 .86", 0.115)
        add(
            add(root, "actuator"),
            "position",
            name="drive",
            joint="travel",
            kp=str(device["kp"]),
            kv=str(device["kv"]),
            ctrllimited="true",
            ctrlrange=span,
        )
        add(add(root, "sensor"), "jointpos", name="encoder", joint="travel")
        for key in ["rail", "carriage"]:
            objects.append(
                dict(
                    body=key,
                    label=key,
                    refs=["brief"],
                    fixed=key == "rail",
                    note="linear-x • " + device["tool"],
                )
            )
    x, y, z = mount
    add(
        world,
        "camera",
        name="layout",
        pos=text((x, y, z + 1.85)),
        xyaxes="1 0 0 0 1 0",
        fovy="43",
    )
    add(
        world,
        "camera",
        name="station",
        pos=text((x + 0.98, y - 1.5, z + 0.91)),
        xyaxes=".837 .547 0 -.237 .362 .902",
        fovy="36",
    )
    add(add(root, "keyframe"), "key", name="home")
    xml = ET.tostring(root, encoding="unicode")
    interface(mj.MjModel.from_xml_string(xml), device)
    limits = (
        [
            f"{a['operation']} → {a['target_mm']} ± {a['tolerance_mm']} mm for final {a['hold_ms']} ms, command {a['command_mm']} mm over {a['duration_ms']} ms"
            for a in task["steps"]
        ]
        if task
        else ["Layout inspection only"]
    )
    spec = dict(
        title=layout["title"],
        goal="Inspect fixtures and optional positioning axis",
        objects=objects,
        views=[dict(camera=k, label=k) for k in ("layout", "station")],
        assumptions=["Known • " + x for x in layout["known"]]
        + ["Estimate • " + x for x in layout["estimates"]]
        + [str(device)],
        questions=layout["questions"],
        acceptance=limits,
        line=dict(layout=layout, device=device, task=task),
    )
    return xml, spec
