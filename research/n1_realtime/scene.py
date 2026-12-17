import hashlib
import os
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco as mj
import numpy as np

BASE = Path(os.environ["BASE"]).resolve()


def vec(a):
    return " ".join(map(str, np.array(a) * 0.001))


def xml():
    raw = (BASE / "scene.xml").read_bytes()
    assert (
        hashlib.sha256(raw).hexdigest()
        == "4743c0d452dcce35a78d4d3097d0c67131b8902d851a8c9d530ee0e8c37c737e"
    )
    r = E.fromstring(raw)
    for a in r.findall("asset/*"):
        for k, v in a.items():
            if k.startswith("file"):
                a.set(k, str(BASE / v))
    w = r.find("worldbody")

    def body(n):
        return w.find(f'.//body[@name="{n}"]')

    def place(n, p):
        body(n).set("pos", vec(p))

    def drop(b, sel):
        for a in b.findall(sel):
            b.remove(a)

    def box(b, n, p, s, c=".24 .4 .48", mass=0, fr="1.3 .002 .0001"):
        return E.SubElement(
            b,
            "geom",
            name=n,
            type="box",
            size=vec(s),
            pos=vec(p),
            rgba=c + " 1",
            mass=str(mass),
            contype="4",
            conaffinity="63",
            friction=fr,
            condim="6",
            solref=".003 1",
        )

    for g in w.findall("geom"):
        if g.get("name", "") in (
            "",
            "receiver",
            "rest0",
            "rest1",
            "plate_rest",
            "x1c_pei_tab_front",
        ):
            w.remove(g)
    for b in w.findall("body"):
        if (
            b.get("name")
            not in "base gate scraper BH_palm BH_f1 BH_f2 BH_thumb gear_motor printed_link sense_pad test30".split()
            and "target" not in b.get("name")
        ):
            w.remove(b)
    eq = r.find("equality")
    for e in list(eq):
        if e.get("name") not in (
            None,
            "fasten_link",
            "fasten_BH_f1",
            "fasten_BH_f2",
            "fasten_BH_thumb",
        ):
            eq.remove(e)
        elif e.tag == "weld":
            e.attrib.update(
                solref=".002 1", solimp=".999 .9999 .0001", torquescale=".08"
            )
    drop(r.find("actuator"), '*[@name="power"]')
    key = r.find("keyframe/key")
    home = key.get("qpos").split()[:33]
    key.set("ctrl", " ".join(key.get("ctrl").split()[:36]))
    key.attrib.pop("qpos")
    # Factory assemblies. No equality joins the four loose parts.
    for n, parent, p in [
        ("sense_pad", "printed_link", [0, -17.3314, 99.4494]),
        ("gear_motor", "BH_f2", [0, 0, 0]),
    ]:
        b = body(n)
        w.remove(b)
        drop(b, "freejoint")
        b.set("pos", vec(p))
        body(parent).append(b)
        if n == "sense_pad":
            b.set("euler", "1.88495559215 0 0")
    palm = body("BH_palm")
    # Replace screw holes by planar snap lands. Keep the original yaw and flex hinges.
    for n in ("BH_palm", "product_rotor", "BH_f1", "BH_f2", "BH_thumb"):
        b = body(n)
        for g in b.findall("geom"):
            if g.get("contype") == "4" and float(g.get("pos").split()[2]) < 0.005:
                b.remove(g)
        if n.startswith("BH_") and n != "BH_palm":
            box(b, n + "_sole", [0, 0, 0], [24, 20, 5])
    box(palm, "stand", [0, 0, -29], [60, 71, 23])
    box(palm, "land", [0, 36, -5.5], [57, 35, 0.5])
    box(body("product_rotor"), "turn", [0, -36, -5.5], [25, 22, 0.5])
    # Free palm, with a side handle that the other hand can squeeze.
    place("BH_palm", [485, -149, 832.05])
    box(palm, "arm", [-88, -94, -23], [36, 108, 9])

    def tab(b, n, p, c, m=0):
        g = box(b, n, p, [44, 16, 21], c, m, "2.1 .012 .001")
        g.set("priority", "1")

    tab(palm, "support", [-112, -172, 7], ".75 .14 .86")
    place("BH_f1", [545, -516, 785.05])
    place("BH_thumb", [625, -313, 785.05])
    place("BH_f2", [417, -46, 785.05])
    place("test30", [361, -448, 800.05])
    for n, v in [("BH_f1", [-81, 0, 40]), ("BH_thumb", [0, -87, 40])]:
        b = body(n)
        box(
            b,
            n + "_bridge",
            [v[0] / 2, v[1] / 2, 22],
            [abs(v[0]) / 2 + 6, abs(v[1]) / 2 + 6, 6],
        )
        tab(b, n + "_tab", v, ".81 .23 .12" if n == "BH_f1" else ".25 .84 .14")
    link = body("printed_link")
    for g in link.findall("geom"):
        if g.get("type") == "box" and float(g.get("pos").split()[2]) < 0.052:
            link.remove(g)
    box(link, "joint_face", [41, 0, 52], [54, 15, 2], ".93 .42 .1")
    tab(link, "link_tab", [60, 0, 75], ".96 .18 .54")
    place("printed_link", [805, 151, 828.55])
    # Return scraper, resting on the bed extension. Side entry clears the print.
    tool = body("scraper")
    drop(tool, "geom")
    place("scraper", [348, 42, 878.56])
    tab(tool, "grip", [0, 0, 29], ".98 .56 .06", 0.042)
    box(tool, "foot", [0, 0, 4], [45, 16, 4], mass=0.006)
    box(tool, "shaft", [175, 0, 4], [175, 7, 3], mass=0.013)
    box(tool, "blade", [355, 37, 5], [6, 45, 5], ".16 .58 .75", 0.014)
    for g in (
        w.find('geom[@name="x1c_pei_256"]'),
        box(w, "receiver", [535, 142, 829.25], [239, 126, 49.25]),
    ):
        g.attrib.update(friction=".28 .001 .0001", priority="2", condim="4")
    # Rule out a gap at the seam.
    r.find("option").set("impratio", "50")
    for n, parent, x, y, z, c in [
        ("knife", "scraper", 0, 0, 50, "1 0 1"),
        ("print", "printed_link", 60, 0, 96, "0 1 1"),
        ("palm", "BH_palm", -112, -172, 28, "0 1 0"),
        ("f1", "BH_f1", -81, 0, 61, "1 0 0"),
        ("thumb", "BH_thumb", 0, -87, 61, "0 0 1"),
        ("block", "test30", 0, 0, 20, "1 1 0"),
    ]:
        E.SubElement(
            r.find("asset"),
            "material",
            name=n + "_ink",
            emission="1",
            specular="0",
            rgba=c + " 1",
        )
        E.SubElement(
            body(parent),
            "geom",
            type="cylinder",
            size=".010 .0001",
            pos=vec([x, y, z + 0.11]),
            material=n + "_ink",
            mass="0",
            contype="0",
            conaffinity="0",
        )
    return E.tostring(r, encoding="unicode"), np.array(home, float)


def model():
    raw, home = xml()
    m = mj.MjModel.from_xml_string(raw)
    m.key_qpos[0, :33] = home
    return m


def start(m):
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    return d


if __name__ == "__main__":
    m = model()
    d = start(m)
    for t in (0, 500):
        if t:
            mj.mj_step(m, d, nstep=t)
        print(m.nq, m.nu, d.ncon)
        for n in (
            "BH_palm",
            "BH_f1",
            "BH_f2",
            "BH_thumb",
            "scraper",
            "printed_link",
            "test30",
        ):
            print(n, d.body(n).xpos * 1000, d.body(n).xquat)
        for c in d.contact:
            if c.dist < -0.0001:
                print(
                    c.dist,
                    [
                        m.body(m.geom_bodyid[i]).name + ":" + m.geom(i).name
                        for i in c.geom
                    ],
                )
