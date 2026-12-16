"""Export the N1 distal accessory and L pads in the finger's local frame (mm)."""
import math
from pathlib import Path
import sys

import cadquery as cq


def build(out):
    out.mkdir(parents=True, exist_ok=False)

    def block(x, y, z, w, d, h):
        return cq.Solid.makeBox(w, d, h, (x - w / 2, y, z))

    def pin(y, r, length):
        return cq.Solid.makeCylinder(r, length, (0, y, 2), (0, 1, 0))

    seat = block(0, 9.15, -8, 19, 2.7, 21).fuse(block(0, 11.85, -8, 19, 1.8, 2))
    for sign in (-1, 1):
        seat = seat.fuse(block(sign*8.4, 11.85, -6, 2.2, 1.8, 19),
                         block(sign*7.5, 13.65, -8, 4, 1.5, 21))
    seat = seat.clean().cut(pin(9, .8, 4))
    tip = 12.6 - math.tan(math.radians(14)) * 11.9
    profile = [(11.85,-6),(13.35,-6),(13.35,13),(tip+.25,24.9),(tip-.25,24.9),(11.85,13)]
    nail = cq.Workplane("YZ", origin=(-7,0,0)).polyline(profile).close().extrude(14).val()
    nail = nail.cut(pin(10,1.25,5))
    lock = pin(9.35,.8,4).fuse(pin(13.35,1.9,1.6))
    pad = block(0,-14,-9,17,5,30).fuse(block(0,-14,21,17,12,2)).clean()
    parts = dict(seat=seat, nail=nail, lock=lock, pad=pad)
    assembly = cq.Assembly(name="N1")
    for name, part in parts.items():
        if not part.isValid() or len(part.Solids()) != 1:
            raise ValueError(name)
        for other in parts.values():
            if other is not part and part.intersect(other).Volume() > 1e-6:
                raise ValueError("Overlap: " + name)
        assembly.add(part, name=name)
        part.exportStep(str(out / (name + ".step")))
    assembly.export(str(out / "N1.step"))


if __name__ == "__main__":
    build(Path(sys.argv[1]))
