"""Read-only observation bridge for the public inspection cell."""

import mujoco as mj
import numpy as np

from ..n1.perception import observe
from ..n1.pressure import normal, adc
from ..n1.servo import Sample
from .build import ID, SIDES, DIGITS, KEYS, build, digest

NAMES = (
    KEYS
    + tuple(n + "_tip" for n in KEYS)
    + tuple(n + "_" + k for n in ("right_f1", "left_f2") for k in ("force", "torque"))
)


class Station:
    def __init__(self):
        self.xml = build()
        self.model = mj.MjModel.from_xml_string(self.xml.decode())
        self.data = mj.MjData(self.model)
        mj.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        mj.mj_forward(self.model, self.data)

    def check(self):
        m, d = self.model, self.data
        if (
            m.nsensordata != 24
            or tuple(m.sensor(i).name for i in range(m.nsensor)) != NAMES
        ):
            raise ValueError("sensor map mismatch")
        if m.ncam != 3 or m.nu != 14 or m.nmesh or m.ntex or m.opt.timestep != 0.001:
            raise ValueError("unexpected station layout")
        if not np.isfinite(d.sensordata).all() or not np.isfinite(d.qpos).all():
            raise ValueError("nonfinite state")
        if any(c.dist < -1e-6 for c in d.contact):
            raise ValueError("initial penetration")
        return dict(
            revision=ID,
            sha256=digest(self.xml),
            time_s=d.time,
            actuators=m.nu,
            channels=m.nsensordata,
            cameras=["head", *SIDES],
            scope="interface_only",
        )

    def calibration(self, name):
        i = self.model.camera(name).id
        return dict(
            position=self.data.cam_xpos[i].copy(),
            rotation=self.data.cam_xmat[i].reshape(3, 3).copy(),
            fovy=np.array([self.model.cam_fovy[i]]),
        )

    def hands(self, mode):
        if mode not in ("vision", "fusion25"):
            raise ValueError("sensor mode")
        loads = np.zeros(6) if mode == "vision" else adc(normal(self.data.sensordata))
        result = {}
        for i, s in enumerate(SIDES):
            tcp = self.data.site(s + "_tcp")
            q = np.array(
                [self.data.joint(s + "_" + k + "_flex").qpos[0] for k in DIGITS]
            )
            result[s] = Sample(
                1000 * tcp.xpos,
                tcp.xmat.reshape(3, 3).copy(),
                q,
                loads[i * 3 : i * 3 + 3].copy(),
            )
        return result

    def capture(self, mode="vision"):
        images = []
        hands = self.hands(mode)
        opt = mj.MjvOption()
        opt.sitegroup[:] = 0
        with mj.Renderer(self.model, height=240, width=320) as r:
            for name in ("head", *SIDES):
                r.update_scene(self.data, camera=name, scene_option=opt)
                images.append(r.render().copy())
                if name == "head":
                    r.enable_depth_rendering()
                    depth = r.render().copy()
                    r.disable_depth_rendering()
        rgb = np.stack(images)
        if (
            not np.isfinite(depth).all()
            or depth.min() <= 0
            or any(np.ptp(x) < 10 for x in rgb)
        ):
            raise ValueError("invalid camera frame")
        wrists = {s: self.calibration(s) for s in SIDES}
        obs = observe(
            round(self.data.time * 1000),
            hands,
            rgb,
            depth,
            self.calibration("head"),
            wrists=wrists,
        )
        return obs, rgb, depth

    def sense(self, mode="vision"):
        """Return calibrated pixels and permitted robot channels, never workpiece poses."""
        observation, rgb, depth = self.capture(mode)
        raw = self.data.sensordata.copy() if mode == "fusion25" else np.zeros(24)
        joints = {
            self.model.joint(i).name: float(self.data.qpos[self.model.jnt_qposadr[i]])
            for i in range(self.model.njnt)
            if self.model.jnt_type[i] == mj.mjtJoint.mjJNT_HINGE
        }
        return dict(
            revision=ID,
            mode=mode,
            observation=observation,
            rgb=rgb,
            depth_m=depth,
            calibration={name: self.calibration(name) for name in ("head", *SIDES)},
            channels=raw,
            joints=joints,
        )
