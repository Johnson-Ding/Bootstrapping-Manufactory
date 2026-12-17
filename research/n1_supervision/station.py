"""Home and camera boundary. Only this module converts physics into observations."""

import hashlib
import json
import zipfile
from pathlib import Path

import mujoco as mj
import numpy as np

from goal_harness import Sample
from perception import observe


def sha(data):
    return hashlib.sha256(data).hexdigest()


def home():
    source = json.loads(Path("source.json").read_text())
    with zipfile.ZipFile("N1.zip") as z:
        files = {k: z.read(k) for k in z.namelist()}
    xml = files.pop("scene.xml")
    assert sha(xml) == source["scene"] and all(
        sha(v) == Path(k).stem for k, v in files.items()
    )
    base = Path("n1/reviews/N1-Maker")
    for name, blob in [("scene.xml", xml), *files.items()]:
        path = base / name
        if not path.exists():
            path.parent.mkdir(exist_ok=True, parents=True)
            with path.open("xb") as out:
                out.write(blob)
        assert path.read_bytes() == blob
    m = mj.MjModel.from_xml_path(str(base / "scene.xml"))
    buf = np.empty(mj.mj_sizeModel(m), np.uint8)
    mj.mj_saveModel(m, None, buf)
    assert sha(buf) == source["compiled"], sha(buf)
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("home").id)
    mj.mj_forward(m, d)
    assert sha(np.r_[d.qpos, d.qvel, d.ctrl].tobytes()) == source["home"]
    assert m.opt.timestep == 0.001
    return m, d


SIDES = ("right", "left")


def pressure(mode, d):
    if mode == "vision":
        return np.zeros(6)
    if mode != "fusion25":
        raise ValueError(mode)
    return np.clip(d.sensordata[:6] + d.sensordata[6:12], 0, 25)


class Plant:
    def __init__(self, mode):
        m, d = self.m, self.d = home()
        self.mode = mode
        self.flex = {
            s: [m.actuator(f"{s}_{f}_flex").id for f in ("f1", "f2", "thumb")]
            for s in SIDES
        }
        self.fidx = {s: m.jnt_qposadr[m.actuator_trnid[self.flex[s], 0]] for s in SIDES}
        self.head = [m.actuator(f"head_{i}_act").id for i in (0, 1)]
        self.product = [
            m.actuator("product_" + n).id
            for n in ("f1_flex", "f2_flex", "thumb_flex", "yaw")
        ]
        self.power = m.actuator("power").id
        self.ms = 0
        self.renderer = mj.Renderer(m, 240, 320, max_geom=3000)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[3] = 0
        self.opt.sitegroup[:] = 0
        self.eye = mj.MjData(m)

    def hands(self):
        d = self.d
        p = pressure(self.mode, d)
        return {
            s: Sample(
                d.site(s + "_tcp").xpos * 1000,
                d.xmat[self.m.site(s + "_tcp").bodyid[0]].reshape(3, 3).copy(),
                d.qpos[self.fidx[s]].copy(),
                p[3 * i : 3 * i + 3].copy(),
            )
            for i, s in enumerate(SIDES)
        }

    def capture(self):
        r, d = self.renderer, self.eye
        d.qpos[:] = self.d.qpos
        mj.mj_forward(self.m, d)
        images, cal = [], {}
        for name in ("head", *SIDES):
            r.update_scene(d, camera=name, scene_option=self.opt)
            r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
            images.append(r.render().copy())
            if name == "head":
                r.enable_depth_rendering()
                z = r.render().copy()
                r.disable_depth_rendering()
            cal[name] = dict(
                position=d.cam(name).xpos.copy(),
                rotation=d.cam(name).xmat.copy(),
                fovy=self.m.cam(name).fovy.copy(),
            )
        self.images = np.stack(images), z
        return observe(
            self.ms,
            self.hands(),
            *self.images,
            cal.pop("head"),
            sha(self.images[0].tobytes() + z.tobytes()),
            cal,
        )

    def step(self, ctrl):
        d = self.d
        d.ctrl[:] = ctrl
        mj.mj_step(self.m, d)
        self.ms += 1
        if abs(d.time - self.ms / 1000) > 1e-6 or not np.isfinite(d.qpos).all():
            raise RuntimeError("physics divergence")
