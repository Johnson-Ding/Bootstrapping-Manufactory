"""BH-03i contact experiment. Pure MJCF transformation before compilation."""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

# Effective isotropic contact hypotheses. Torsion and rolling in metres.
PARAM = {
    "plastic": (1.34, 0.0055, 0.00018),
    "pad": (1.75, 0.0065, 0.00032),
    "pin": (1.30, 0.004, 0.00016),
    "support": (1.23, 0.005, 0.00020),
}
HANDS = {s + "_" + f for s in ["left", "right"] for f in ["f1", "f2", "thumb"]}
PLASTIC = HANDS | {
    "left_BH03",
    "right_BH03",
    "left_rotor",
    "right_rotor",
    "BH_palm",
    "BH_f1",
    "BH_f2",
    "BH_thumb",
    "product_rotor",
    "product_f1",
    "product_f2",
    "product_thumb",
    "printed_link",
}
SUPPORTS = {
    "table",
    "rail1",
    "rail-1",
    "post",
    "bench",
    "floor",
    "x1c_pei_256",
    "x1c_pei_tab_front",
    "x1c_bed_carriage",
}


def role(b, g):
    if g.get("name") in SUPPORTS:
        return "support"
    if b == "cross_pin" or (b == "part" and g.get("type") == "cylinder"):
        return "pin"
    if b == "sense_pad":
        return "pad"
    if b in PLASTIC:
        size = np.fromstring(g.get("size", ""), sep=" ")
        return "pad" if np.array_equal(size, [0.0115, 0.0024, 0.0145]) else "plastic"


def vec(a):
    return " ".join(f"{x:.12g}" for x in a)


def modify(xml, layer="T", root=None):
    """A preserved, B contacts only, T adds finish, G shifts pads, W wraps, L adds local pads."""
    assert layer in ("A", "B", "T", "G", "D", "W", "L")
    tree = ET.fromstring(xml)
    if root:
        for node in tree.findall("./asset/*[@file]"):
            node.set("file", str((Path(root) / node.get("file")).resolve()))
    if layer == "A":
        return ET.tostring(tree, encoding="unicode")
    finish = layer in ("T", "G", "D", "W", "L")
    if finish:
        assets = tree.find("asset")
        for key in ["grain", "tread"]:
            ET.SubElement(
                assets,
                "texture",
                name=key,
                type="cube",
                **{
                    "file" + side: str(Path(__file__).with_name(key + ".png").resolve())
                    for side in ["up", "down", "left", "right", "front", "back"]
                },
            )
            ET.SubElement(
                assets,
                "material",
                name=key,
                texture=key,
                specular=".11",
                shininess=".08",
                roughness=".85",
                metallic="0",
            )
    world = tree.find("worldbody")
    for body in [world, *world.iter("body")]:
        b = body.get("name", "")
        for g in body.findall("geom"):
            kind = role(b, g)
            if not kind:
                continue
            mesh = g.get("mesh", "")
            ispad = kind == "pad" or "_tactile" in mesh or "_rib" in mesh
            physical = g.get("contype", "1") != "0" or g.get("conaffinity", "1") != "0"
            if physical:
                mu, t, r = PARAM[kind]
                if b == "part":
                    mu += float(g.get("friction").split()[0]) - 1.1
                g.attrib.update(friction=vec([mu, t, r]), condim="6")
                if layer != "D":
                    g.attrib.update(
                        solref=".005 1.1" if kind == "pad" else ".004 1.05",
                        solimp=".88 .95 .0008 .5 2"
                        if kind == "pad"
                        else ".90 .96 .0008 .5 2",
                    )
            if finish and g.get("name") != "floor" and g.get("group") != "3":
                g.set("material", "tread" if ispad else "grain")
                if "_rib" in mesh:
                    g.set("rgba", ".35 .46 .49 1")
            if layer == "G" and b in HANDS and ispad:
                # Shift the pad box and all its original mesh pieces together.
                # Still inside the original touch site, unchanged sensor envelope.
                s = 1 if b.endswith("thumb") else -1
                c, a = np.cos(np.pi / 10), np.sin(np.pi / 10)
                offset = np.array(
                    [0, s * (0.0009 * c + 0.0004 * a), -0.0009 * a + 0.0004 * c]
                )
                g.set("pos", vec(np.fromstring(g.get("pos"), sep=" ") + offset))
    if layer in ("W", "L"):
        from wrap import upgrade

        upgrade(tree, role, layer)
    return ET.tostring(tree, encoding="unicode")


if __name__ == "__main__":
    from PIL import Image

    y, x = np.indices((256, 256))
    grain = np.random.default_rng(744).normal(240, 10, x.shape)
    lines = np.minimum((x + y) % 14, (x - y) % 14) < 3
    for name, values in [("grain", grain), ("tread", grain - 83 * lines)]:
        Image.fromarray(np.clip(values, 0, 255).astype("uint8")).convert("RGB").save(
            Path(__file__).with_name(name + ".png")
        )
