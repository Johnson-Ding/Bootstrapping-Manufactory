"""Check the rendered link transforms against MuJoCo FK with no dynamics steps."""
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np


def check(scene, sdk, samples):
    for path, stock in ((scene, False), (sdk, True)):
        m = mj.MjModel.from_xml_path(path)
        d = mj.MjData(m)
        errors = []
        for frame in json.loads(Path(samples).read_text()):
            q = frame["q"]
            mj.mj_resetDataKeyframe(m, d, 0)
            for i in range(m.njnt):
                name = m.joint(i).name
                if name in q:
                    d.joint(name).qpos[0] = q[name]
            mj.mj_forward(m, d)
            c, s = np.cos(q["heading"]), np.sin(q["heading"])
            drive = np.array([[c, -s, 0, q["x"]], [s, c, 0, q["y"]],
                              [0, 0, 1, 0], [0, 0, 0, 1]])
            for name, values in frame["bodies"].items():
                if name.startswith(("EE_BODY_", "ee_finger_")) != stock:
                    continue
                body = d.body(name)
                pose = np.eye(4)
                pose[:3, :3] = body.xmat.reshape(3, 3)
                pose[:3, 3] = body.xpos
                err = np.abs(drive @ pose - np.array(values).reshape(4, 4).T).max()
                errors.append(err)
                if not err < 1e-8:
                    raise ValueError((frame["t"], name, err))
        print("SDK" if stock else "workcell", len(errors), "transforms, max error", max(errors))


if __name__ == "__main__":
    check(*sys.argv[1:])
