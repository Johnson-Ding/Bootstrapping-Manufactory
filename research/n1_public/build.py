"""Generate a standalone MJCF with the project's public BH-03i inspection rig."""

from pathlib import Path
from xml.etree import ElementTree as ET
import hashlib

ID = "N1-Public-01"
ROOT = Path(__file__).resolve().parents[2]
SIDES = ("right", "left")
DIGITS = ("f1", "f2", "thumb")
KEYS = tuple(f"{s}_{f}" for s in SIDES for f in DIGITS)
add = ET.SubElement
metal = ".32 .42 .52 1"
blue = ".11 .43 .72 1"
snow = ".79 .84 .86 1"
rubber = ".04 .31 .34 1"
amber = ".96 .57 .10 1"


def vec(xs):
    return " ".join(f"{x:.8g}" for x in xs)


def box(parent, pos, half, color, **attrs):
    return add(
        parent, "geom", type="box", pos=vec(pos), size=vec(half), rgba=color, **attrs
    )


def loose(world, name, pos):
    b = add(world, "body", name=name, pos=vec(pos))
    add(b, "freejoint", name=name + "_free")
    return b


def build():
    model = ET.parse(ROOT / "robot/scene.xml").getroot()
    model.set("model", ID)
    world = model.find("worldbody")
    sensor = model.find("sensor")
    # qpos0 includes free body poses, unlike the original fixed-base key.
    model.find("keyframe/key").attrib.pop("qpos")
    add(
        model.find("visual"),
        "global",
        azimuth="135",
        elevation="-22",
        offwidth="640",
        offheight="480",
    )
    add(model, "statistic", center=".53 0 .93", extent="1.9")
    for side in SIDES:
        palm = world.find(f".//body[@name='{side}_palm']")
        add(
            palm,
            "site",
            name=side + "_tcp",
            pos="0 0 -.114",
            size=".001",
            rgba="0 0 0 0",
        )
    for name in KEYS:
        digit = world.find(f".//body[@name='{name}_flex']")
        sign = -1 if name.endswith("thumb") else 1
        # L-shaped tactile surface, split into face and distal tip.
        box(digit, (sign * 0.013, 0, -0.074), (0.001, 0.011, 0.015), rubber)
        box(digit, (sign * 0.005, 0, -0.090), (0.009, 0.011, 0.001), rubber)
        add(
            digit,
            "site",
            name=name + "_tip",
            type="box",
            pos=vec((sign * 0.005, 0, -0.090)),
            size=".0091 .0111 .0011",
            rgba="0 0 0 0",
        )
        add(sensor, "touch", name=name + "_tip", site=name + "_tip")
    for name in ("right_f1", "left_f2"):
        digit = world.find(f".//body[@name='{name}_flex']")
        nail = add(digit, "body", name=name + "_nail", pos="-.013 0 -.074")
        box(nail, (0, 0, 0), (0.001, 0.007, 0.014), metal)
        # Thin inclined extension, a contact proxy for the N1 accessory.
        box(
            nail,
            (0.00145, 0, -0.01975),
            (0.00025, 0.007, 0.006),
            amber,
            euler="0 -.244346 0",
        )
        add(nail, "site", name=name + "_root", size=".001", rgba="0 0 0 0")
        for kind in ("force", "torque"):
            add(sensor, kind, name=name + "_" + kind, site=name + "_root")
    # Independent, untextured room and a 780 mm bench.
    box(world, (1.45, 0, 1.05), (0.025, 1.55, 1.05), snow, name="wall")
    box(world, (0.1, 1.5, 1.05), (1.325, 0.025, 1.05), metal)
    box(world, (0.74, 0, 0.755), (0.475, 0.72, 0.025), ".53 .62 .68 1", name="bench")
    for x in (0.32, 1.16):
        for y in (-0.65, 0.65):
            box(world, (x, y, 0.365), (0.026, 0.026, 0.365), metal)
    for z in (1.1, 1.42, 1.74):
        box(world, (1.416, 0, z), (0.009, 1.3, 0.008), blue)
    # An open build bay with a removable coupon and a separate parts rack.
    box(world, (0.966, 0, 0.798), (0.163, 0.189, 0.018), metal, name="bay")
    box(world, (0.966, 0, 0.819), (0.14, 0.16, 0.003), ".9 .70 .23 1", name="bed")
    for y in (-0.176, 0.176):
        box(world, (1.094, y, 0.98), (0.014, 0.012, 0.164), metal)
    box(world, (1.094, 0, 1.16), (0.014, 0.188, 0.016), blue)
    box(
        loose(world, "link", (0.93, 0, 0.833)),
        (0, 0, 0),
        (0.049, 0.019, 0.011),
        ".96 .94 .88 1",
    )
    box(world, (0.79, 0.38, 0.791), (0.15, 0.145, 0.011), metal)
    for i, key in enumerate(DIGITS):
        b = loose(world, "module_" + key, (0.75, 0.29 + i * 0.083, 0.819))
        box(b, (0, 0, 0), (0.059, 0.018, 0.017), snow)
        box(b, (-0.042, 0, 0.019), (0.015, 0.014, 0.002), rubber)
    # A new blunt paddle on a pedestal. No imported scraper surface.
    box(world, (0.58, -0.196, 0.814), (0.038, 0.026, 0.034), metal)
    tool = loose(world, "scraper", (0.58, -0.196, 0.87))
    box(tool, (0, 0, -0.016), (0.022, 0.022, 0.006), metal)
    box(tool, (-0.015, 0, 0.018), (0.007, 0.011, 0.028), metal, name="grip_stem")
    box(
        tool,
        (-0.045, 0, 0.027),
        (0.042, 0.016, 0.015),
        amber,
        euler="0 -.785398163 0",
        name="handle",
    )
    box(tool, (0.054, 0, -0.018), (0.032, 0.038, 0.004), snow)
    # Stop the horizontal pin rolling off the supply slot.
    for y in (0.177, 0.203):
        box(world, (0.54, y, 0.785), (0.05, 0.004, 0.005), metal)
    add(
        loose(world, "pin", (0.54, 0.19, 0.786)),
        "geom",
        type="cylinder",
        size=".006 .031",
        euler="0 1.570796327 0",
        rgba=".94 .71 .19 1",
    )
    box(
        loose(world, "weight", (0.613, 0.015, 0.807)),
        (0, 0, 0),
        (0.027, 0.027, 0.027),
        blue,
    )
    ET.indent(model)
    return ET.tostring(model, encoding="utf-8") + b"\n"


def digest(data):
    return hashlib.sha256(data).hexdigest()
