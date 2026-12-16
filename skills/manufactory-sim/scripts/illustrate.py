import json, tempfile, os, subprocess
from pathlib import Path
import numpy as np
import mujoco as mj


def render(review):
    renderer = Path(
        os.getenv("FACTORY_STILL", Path(__file__).with_name("preview_still.py"))
    )
    if not renderer.is_file():
        raise ValueError(
            "Configure the local Blender still renderer with FACTORY_STILL"
        )
    m = mj.MjModel.from_xml_path(str(review / "scene.xml"))
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("home").id)
    mj.mj_forward(m, d)
    with tempfile.TemporaryDirectory() as tmp:
        p = Path(tmp)
        camera = d.camera("station")
        (p / "camera.json").write_text(
            json.dumps(
                dict(
                    rot=camera.xmat.tolist(),
                    pos=camera.xpos.tolist(),
                    fovy=float(m.camera("station").fovy[0]),
                )
            )
        )
        parts = []
        for i in range(m.ngeom):
            kind = int(m.geom_type[i])
            if m.geom_group[i] == 3 or kind not in (5, 6, 7):
                continue
            material = m.geom_matid[i]
            color = m.mat_rgba[material] if material >= 0 else m.geom_rgba[i]
            if color[3] < 0.1:
                continue
            if kind == 7:
                k = m.geom_dataid[i]
                v = m.mesh_vertadr[k]
                f = m.mesh_faceadr[k]
                np.savez(
                    p / f"{len(parts)}.npz",
                    v=m.mesh_vert[v : v + m.mesh_vertnum[k]],
                    f=m.mesh_face[f : f + m.mesh_facenum[k]],
                )
            parts.append(
                [
                    kind,
                    d.geom_xpos[i].tolist(),
                    d.geom_xmat[i].tolist(),
                    m.geom_size[i].tolist(),
                    color[:3].tolist(),
                    m.body(m.geom_bodyid[i]).name,
                ]
            )
        (p / "objects.json").write_text(json.dumps(parts))
        subprocess.run(
            [
                os.getenv("BLENDER", "blender"),
                "-b",
                "--factory-startup",
                "--python-exit-code",
                "1",
                "-P",
                str(renderer),
                "--",
                tmp,
            ],
            stdout=subprocess.DEVNULL,
            timeout=300,
            check=True,
        )
        (review.parent.parent / (review.name + "-blender-v1.png")).write_bytes(
            (p / "studio.png").read_bytes()
        )
