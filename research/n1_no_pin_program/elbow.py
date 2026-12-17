"""Local L pad. All millimetre coordinates are in the distal shell frame."""

import xml.etree.ElementTree as ET
from itertools import product

import numpy as np

from wrap import FINGERS, arr, physical, vec

# (centre, full dimensions). +y points towards the opposing finger.
# Ends meet at z=21, with no duplicated material in the bend.
LEGS = (
    ((0, 11.5, 6), (17, 5, 30)),
    ((0, 8, 22), (17, 12, 2)),
)


def distal():
    """R4 white housing. Round only the free end, retain embedded collar."""
    pts = []
    for sx, sy in product((-1, 1), repeat=2):
        for a in np.linspace(0, np.pi / 2, 11):
            radial = np.array([sx * np.cos(a), sy * np.sin(a)])
            corner = np.array([sx * 8.5, sy * 5.0])
            pts.append([*(corner + 4 * radial), -20.5])
            for b in np.linspace(0, np.pi / 2, 11)[:-1]:
                pts.append([*(corner + 4 * np.cos(b) * radial), 17 + 4 * np.sin(b)])
        pts.append([sx * 8.5, sy * 5, 21])
    return vec(np.ravel(pts) * 0.001)


def elbow(body):
    n = body.get("name")
    sign = 1 if n.endswith("thumb") else -1
    shaft, base, pad = [g for g in body.findall("geom") if physical(g)]
    np.testing.assert_allclose(arr(base, "size"), [0.0125, 0.009, 0.0205])
    for g in body.findall("geom"):
        if "_tactile" in g.get("mesh", "") or "_rib" in g.get("mesh", ""):
            body.remove(g)
    for g in (shaft, base, pad):
        for k in ("contype", "conaffinity"):
            g.set(k, str(int(g.get(k)) | 64))
    # The original visible shell stays intact. Its rounded corner must not
    # be replaced by the bounding box underneath the L's inside corner.
    base.attrib.pop("size")
    base.attrib.update(type="mesh", mesh="L_housing", name=n + "_housing")
    body.remove(pad)
    body.remove(body.find(f"site[@name='{n}']"))
    for i, (p, d) in enumerate(LEGS):
        name = n + ("_tip" if i else "")
        skin = ET.SubElement(
            body,
            "body",
            name=name + "_skin",
            pos=base.get("pos"),
            euler=base.get("euler"),
        )
        pos = vec(np.array(p) * [0.001, sign * 0.001, 0.001])
        size = vec(np.array(d) * 0.0005)
        g = ET.SubElement(skin, "geom", attrib=pad.attrib.copy())
        g.attrib.pop("euler")
        g.attrib.update(
            type="box",
            name=name + "_patch",
            group="0",
            pos=pos,
            size=size,
            material="tread",
            rgba=".13 .53 .51 1",
            solref=".002 1.05" if i else ".0038 1.05",
            solimp=".88 .95 .0008 .5 2",
        )
        ET.SubElement(
            skin,
            "site",
            name=name,
            type="box",
            pos=pos,
            size=vec(np.array(d) * 0.0005 + 1e-9),
            rgba="0 0 0 0",
        )


def install(tree):
    ET.SubElement(tree.find("asset"), "mesh", name="L_housing", vertex=distal())
    sensors = tree.find("sensor")
    assert [n.get("name") for n in sensors] == list(FINGERS)
    for n in FINGERS:
        ET.SubElement(sensors, "touch", name=n + "_tip", site=n + "_tip")
