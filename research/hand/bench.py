"""Public MuJoCo contact bench. Scripted pads, free body, independent scoring."""
from pathlib import Path
import json
import sys

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "skills/manufactory-sim/scripts"))
from episode import Recorder, freeze, score

XML = """<mujoco>
<option timestep=".001" integrator="implicitfast" cone="elliptic" impratio="10"/>
<default><geom friction="1 .005 .0001" solref=".005 1"/></default>
<worldbody>
<geom name="table" type="plane" size=".25 .25 .01"/>
<body name="part" pos="0 0 .015"><freejoint/>
<geom name="part" type="box" size=".015 .015 .015" mass=".04"/></body>
<body pos="0 -.035 .016"><joint name="a0" type="slide" axis="1 0 0"/><joint name="a1" type="slide" axis="0 1 0"/><joint name="a2" type="slide" axis="0 0 1"/><geom name="a" type="box" size=".012 .005 .012"/></body>
<body pos="0 .035 .016"><joint name="b0" type="slide" axis="1 0 0"/><joint name="b1" type="slide" axis="0 1 0"/><joint name="b2" type="slide" axis="0 0 1"/><geom name="b" type="box" size=".012 .005 .012"/></body>
</worldbody><actuator><position joint="a0" kp="2500" kv="12"/><position joint="a1" kp="2500" kv="12"/><position joint="a2" kp="2500" kv="12"/><position joint="b0" kp="2500" kv="12"/><position joint="b1" kp="2500" kv="12"/><position joint="b2" kp="2500" kv="12"/></actuator></mujoco>"""


def policy(t, release_early):
    # Commands depend only on the clock. No access to poses or examiner.
    x = np.interp(t, [800, 1200], [0, .05])
    z = np.interp(t, [400, 700, 1400, 1700], [.016, .056, .056, .016])
    opening = 970 if release_early else 1800
    y = np.interp(t, [50, 250, opening, opening+120], [.035, .0194, .0194, .035])
    return [[x, -y, z], [x, y, z]]


def sample(model, data):
    forces = dict(a=0., b=0., table=0.)
    for i, c in enumerate(data.contact):
        names = [model.geom(int(g)).name for g in c.geom]
        if "part" in names:
            names.remove("part")
            f = np.zeros(6)
            mj.mj_contactForce(model, data, i, f)
            forces[names[0]] += float(f[0])
    body = data.geom("part")
    pos = body.xpos * 1000
    bottom = pos[2] - 15 * abs(body.xmat[6:]).sum()
    a, b = forces["a"], forces["b"]
    support = forces["table"] > .01
    return [pos.tolist(), (((data.geom("a").xpos + data.geom("b").xpos) / 2)*1000).tolist(),
            float(bottom), max(a,b) > .01, min(a,b) > .1, not support, support]


def run(folder, early):
    model = mj.MjModel.from_xml_string(XML)
    data = mj.MjData(model)
    snapshot = freeze(dict(xml=XML, engine=mj.__version__, early=early),
                      dict(id="rigid-v1", steps=[]), dict(center_mm=[0,0,15]))
    rec = Recorder(folder, snapshot)
    for t in range(1, 2401):
        data.ctrl[:] = np.subtract(policy(t, early), policy(0, early)).ravel()
        mj.mj_step(model, data)
        mj.mj_forward(model, data)
        rec.note(t, "sample", row=sample(model, data), violations=[], assembly=None)
    pin = rec.close(t, "completed", "end of scripted motion")
    return score(folder, pin)


if __name__ == "__main__":
    root = Path(sys.argv[1])
    root.mkdir(parents=True, exist_ok=False)
    print(json.dumps({key: run(root/key, key=="early") for key in ("carry","early")}))
