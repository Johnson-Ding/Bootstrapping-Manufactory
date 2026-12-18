"""Run from project root with python -m studio.export_rig."""
from pathlib import Path
import json
import mujoco as mj
import numpy as np
from research.n1_public.protocol import plant
from research.n1_public.grip import command

def values(x):
    return np.asarray(x, dtype=float).round(6).tolist()

def export():
    m, d = plant()
    parts = []
    for i in range(m.ngeom):
        g = m.geom(i)
        if not g.type[0]:
            continue
        parts.append([int(g.type[0]),int(g.bodyid[0]),values(g.size),values(g.pos),values(g.quat),values(g.rgba[:3])])
    bundle = dict(parts=parts)
    for variant in ["release","hold"]:
        m, d = plant()
        frames = []
        for ms in range(2201):
            if ms:
                d.ctrl[:] = command(ms-1, variant)
                mj.mj_step(m,d)
            if ms%20==0 or ms in (1184,1499):
                copy=mj.MjData(m)
                mj.mj_copyData(copy,m,d)
                mj.mj_forward(m,copy)
                frames.append([ms,values(copy.xpos),values(copy.xquat)])
        bundle[variant]=frames
    Path(__file__).with_name("rig.json").write_text(json.dumps(bundle,separators=(',',':'))+'\n')

if __name__ == '__main__':
    export()
