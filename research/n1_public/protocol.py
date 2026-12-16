"""Shared public Harness boundary. No observations are fed to the clock policy."""

from pathlib import Path
import importlib.util
import mujoco as mj
from xml.etree import ElementTree as ET
from .build import build, loose, box, blue, metal, digest

TASK = "N1-Public-01-Grip-01"
STEPS = 2200


def scene():
    root = ET.fromstring(build())
    root.set("model", TASK)
    world = root.find("worldbody")
    box(world, (0.524, -0.315, 0.819), (0.016, 0.048, 0.039), metal, name="stand")
    box(
        loose(world, "coupon", (0.524, -0.315, 0.883)),
        (0, 0, 0),
        (0.018, 0.043, 0.025),
        blue,
        mass=".06",
        name="coupon",
    )
    ET.indent(root)
    return ET.tostring(root, encoding="utf-8")


_source = (
    Path(__file__).resolve().parents[2] / "skills/manufactory-sim/scripts/episode.py"
)
_spec = importlib.util.spec_from_file_location("public_episode", _source)
episode = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(episode)

EXAM = dict(
    id=TASK,
    force_N=0.1,
    grip_ms=100,
    lift_mm=15,
    drift_mm=8,
    hold_ms=500,
    steps_ms=STEPS,
)


def snapshot(mode):
    return episode.freeze(
        dict(
            id=TASK,
            xml_sha256=digest(scene()),
            engine=mj.__version__,
            policy="clock-v1",
            variant=mode,
        ),
        EXAM,
        dict(key="home", coupon_mm=[524, -315, 883]),
        vision_only=False,
    )


def plant():
    m = mj.MjModel.from_xml_string(scene().decode())
    if m.nu != 14 or m.opt.timestep != 0.001 or m.neq != 0:
        raise ValueError("unexpected dynamics")
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("home").id)
    mj.mj_forward(m, d)
    if any(c.dist < -1e-6 for c in d.contact):
        raise ValueError("initial overlap")
    return m, d
