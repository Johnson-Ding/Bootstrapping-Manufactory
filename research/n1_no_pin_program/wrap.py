"""W variant of the T finish. Work in the distal shell's local frame."""

import xml.etree.ElementTree as ET
from itertools import product

import numpy as np

# Effective friction lengths in metres. No adhesion or kinematic grasp.
MU = {
    "pad": (1.75, 0.0020, 0.00012),
    "plastic": (1.34, 0.0012, 0.00008),
    "pin": (1.30, 0.0006, 0.00004),
    "support": (1.23, 0.0008, 0.00006),
    "metal": (1.12, 0.0005, 0.00004),
}
FINGERS = tuple(s + "_" + f for s in ("right", "left") for f in ("f1", "f2", "thumb"))


def vec(x):
    return " ".join(f"{v:.12g}" for v in x)


def arr(g, key):
    return np.fromstring(g.get(key, ""), sep=" ")


def shape():
    # Minkowski sum of a box and 1.5 mm ball. Flat centre, rounded transitions.
    half = np.array([13.3, 11.55, 17.05])
    vertices = []
    for signs in product((-1, 1), repeat=3):
        for i in range(5):
            for j in range(5 - i):
                direction = np.array([i, j, 4 - i - j])
                vertices.append(
                    signs * (half - 1.5 + 1.5 * direction / np.linalg.norm(direction))
                )
    # Shallow 0.25 mm crown with a central contact patch.
    for x, y, z in product((-1, 1), repeat=3):
        vertices.extend([[x * 5, y * 11.8, z * 8], [x * 9, y * 11.7, z * 12]])
    return vec(np.ravel(vertices) * 0.001)


def physical(g):
    return g.get("class") != "visual" and (
        int(g.get("contype", "1")) or int(g.get("conaffinity", "1"))
    )


def coat(g, kind, delta=0):
    mu, t, r = MU[kind]
    g.attrib.update(condim="6", friction=vec([mu + delta, t, r]))


def wrap(body):
    name = body.get("name")
    s = 1 if name.endswith("thumb") else -1
    geoms = body.findall("geom")
    shaft, base, pad = [g for g in geoms if physical(g)]
    np.testing.assert_allclose(arr(base, "size"), [0.0125, 0.009, 0.0205])
    for g in geoms:
        if "_tactile" in g.get("mesh", "") or "_rib" in g.get("mesh", ""):
            body.remove(g)
    # Enable finger-finger contacts. Other original mask bits stay identical.
    for g in (shaft, base, pad):
        g.set("contype", str(int(g.get("contype")) | 64))
        g.set("conaffinity", str(int(g.get("conaffinity")) | 64))
    a = arr(base, "euler")[0]
    c, t = np.cos(a), np.sin(a)
    R = np.array([[1, 0, 0], [0, c, -t], [0, t, c]])
    origin = arr(base, "pos")
    # The skin replaces the distal portion of the original collision box.
    # The short collar underneath the bevel is internal, not a second pad.
    base.attrib.update(pos=vec(origin + R @ [0, 0, -0.0155]), size=".0125 .009 .005")
    center = vec(origin + R @ [0, s * 0.0022, 0.00505])
    site = body.find(f"site[@name='{name}']")
    body.remove(site)
    body.remove(pad)
    # Rigid, massless child isolates native touch from shell contacts and rays.
    skin = ET.SubElement(
        body, "body", name=name + "_skin", pos=center, euler=base.get("euler")
    )
    for k in ("size", "pos", "euler"):
        pad.attrib.pop(k)
    pad.attrib.update(
        type="mesh",
        mesh="wrap_cap",
        name=name + "_cap",
        group="0",
        material="tread",
        rgba=".135 .40 .415 1",
        solref=".0038 1.05",
        solimp=".88 .95 .0008 .5 2",
    )
    skin.append(pad)
    site.attrib.pop("euler")
    site.attrib.update(pos="0 0 0", size=".0133 .0118 .01705")
    skin.append(site)


def upgrade(tree, role, layer="W"):
    fit = wrap
    if layer == "L":
        from elbow import elbow, install

        install(tree)
        fit = elbow
    else:
        assert layer == "W"
        ET.SubElement(tree.find("asset"), "mesh", name="wrap_cap", vertex=shape())
    world = tree.find("worldbody")
    found = set()
    for body in [world, *world.iter("body")]:
        b = body.get("name", "")
        for g in body.findall("geom"):
            if not physical(g):
                continue
            if b in FINGERS or b in (
                "left_BH03",
                "right_BH03",
                "left_rotor",
                "right_rotor",
            ):
                side = 128 if b.startswith("right") else 256
                g.set("contype", str(int(g.get("contype")) | side))
                g.set("conaffinity", str(int(g.get("conaffinity")) | (384 - side)))
            kind = role(b, g)
            if b in ("right_BH03", "left_BH03", "BH_palm") and np.array_equal(
                arr(g, "size"), [0.039, 0.007, 0.0018]
            ):
                kind = "pad"
                g.set("solref", ".005 1.1")
                g.set("solimp", ".88 .95 .0008 .5 2")
            if b == "part":
                kind = (
                    "pin"
                    if g.get("type") == "cylinder" and arr(g, "size")[0] <= 0.0021
                    else "plastic"
                )
                # T classified every cylinder as a pin. Preserve input perturbation.
                ref = 1.30 if g.get("type") == "cylinder" else 1.1
                coat(g, kind, arr(g, "friction")[0] - ref)
                continue
            if b in ("gear_motor", "power_driver", "test30") or b.startswith(
                ("loose", "offcut", "pcb", "bin", "wirecoil", "driver")
            ):
                kind = "plastic"
            if b == "spindle" or b.startswith(("BH_M3", "screw_", "fastener")):
                kind = "metal"
            if kind:
                coat(g, kind)
        if b in FINGERS:
            fit(body)
            found.add(b)
    assert found == set(FINGERS)
