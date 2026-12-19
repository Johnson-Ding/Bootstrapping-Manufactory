"""Build a private, display-only workcell from matching local assets. No simulation steps."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

import mujoco as mj
import numpy as np


def link(m, i):
    name = m.body(i).name
    item = dict(name=name, parent=m.body(m.body_parentid[i]).name,
                pos=m.body_pos[i].tolist(), quat=m.body_quat[i].tolist())
    if m.body_jntnum[i]:
        j = m.body_jntadr[i]
        if m.body_jntnum[i] != 1 or m.jnt_type[j] not in (2, 3):
            raise ValueError(f"Unsupported joints on {name}")
        a = m.jnt_qposadr[j]
        item["joint"] = dict(
            name=m.joint(j).name, slide=bool(m.jnt_type[j] == 2),
            axis=m.jnt_axis[j].tolist(), pivot=m.jnt_pos[j].tolist(),
            limits=m.jnt_range[j].tolist() if m.jnt_limited[j] else None,
            ref=float(m.qpos0[a]), home=float(m.key(0).qpos[a]) if m.nkey else 0.)
    return item


def transform(m, i):
    return [m.body(m.geom_bodyid[i]).name, m.geom_pos[i].tolist(), m.geom_quat[i].tolist()]


def collect(scene, sdk, tmp):
    m = mj.MjModel.from_xml_path(str(scene))
    base = m.body("base").id
    robot = [i for i in range(m.nbody) if m.body_rootid[i] == base]
    links = [link(m, i) for i in robot]
    parts = {str(i): transform(m, i) for i in range(m.ngeom) if m.geom_bodyid[i] in robot}
    cameras = {}
    for name in ("head", "left", "right"):
        cam = m.camera(name)
        cameras[name] = dict(body=m.body(cam.bodyid[0]).name, pos=cam.pos.tolist(),
                             quat=cam.quat.tolist(), fov=float(cam.fovy[0]))
    # The stock RB-Y1 parallel tool is a sibling of the force sensor at arm link 6.
    # Keep both bodies and the two opposing slides, without importing the SDK robot twice.
    stock = mj.MjModel.from_xml_path(str(sdk))
    jaws, arrays = [], {}
    for i in range(stock.nbody):
        if not stock.body(i).name.startswith(("EE_BODY_", "ee_finger_")):
            continue
        item = link(stock, i)
        item["tool"] = "jaw"
        links.append(item)
        for g in np.flatnonzero((stock.geom_bodyid == i) & (stock.geom_group == 2)
                                & (stock.geom_type == mj.mjtGeom.mjGEOM_MESH)):
            k = stock.geom_dataid[g]
            v, f = stock.mesh_vertadr[k], stock.mesh_faceadr[k]
            arrays[f"v{g}"] = stock.mesh_vert[v:v + stock.mesh_vertnum[k]]
            arrays[f"f{g}"] = stock.mesh_face[f:f + stock.mesh_facenum[k]]
            mat = stock.geom_matid[g]
            rgb = stock.mat_rgba[mat] if mat >= 0 else stock.geom_rgba[g]
            jaws.append([int(g), transform(stock, g), rgb[:3].tolist()])
    if len(links) != 43 or not jaws:
        raise ValueError("Expected RB-Y1 with BH-03i and the six standard gripper bodies")
    np.savez(tmp / "jaw.npz", **arrays)
    (tmp / "input.json").write_text(json.dumps(dict(links=links, cameras=cameras,
                                                     parts=parts, jaws=jaws)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ("scene", "sdk", "blend", "out"):
        p.add_argument("--" + arg, type=Path, required=True)
    a = p.parse_args()
    os.umask(0o077)
    out = a.out.resolve()
    if out.suffix != ".rbcell" or out.is_relative_to(Path(__file__).resolve().parents[1]):
        p.error("Choose an external .rbcell file outside this repository")
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out.parent) as folder:
        tmp = Path(folder)
        collect(a.scene, a.sdk, tmp)
        subprocess.run(["blender", "--factory-startup", "-b", "-Y", str(a.blend),
                        "--python-exit-code", "1", "-P", str(Path(__file__).with_name("pack_cell.py")),
                        "--", folder], check=True)
        os.replace(tmp / "model.gz", out)
    print(out, out.stat().st_size, "bytes")


if __name__ == "__main__":
    main()
