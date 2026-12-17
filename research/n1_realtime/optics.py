"""Calibrated RGB markers and M4lite input. Only images and intrinsics leave capture."""

import hashlib

import mujoco as mj
import numpy as np

from pixel import pixel

COLORS = dict(module=3, knife=5, print=3, palm=2, f1=4, thumb=1, block=6)


def locate(cam, code, z):
    rgb, p, R, f = cam
    mask = np.all(np.where(np.array([4, 2, 1]) & code, rgb > 230, rgb < 26), axis=2)
    y, x = np.where(mask)
    if len(x) < 9:
        return
    ray = R @ np.array(
        [x.mean() + 0.5 - rgb.shape[1] / 2, rgb.shape[0] / 2 - y.mean() - 0.5, -f]
    )
    if ray[2] >= -1:
        return
    return (p + ray * ((z - p[2]) / ray[2]))[:2]


class Camera:
    def __init__(self, m):
        self.r = mj.Renderer(m, 240, 320, max_geom=3000)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[3] = 0
        self.opt.sitegroup[:] = 0
        self.f = {
            n: 120 / np.tan(np.radians(m.cam(n).fovy[0] / 2))
            for n in ("head", "right", "left")
        }

    def capture(self, d):
        cams = []
        for n in self.f:
            self.r.update_scene(d, camera=n, scene_option=self.opt)
            self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
            rgb = self.r.render().copy()
            if n == "head":
                self.r.enable_depth_rendering()
                depth = self.r.render().copy()
                self.r.disable_depth_rendering()
            c = d.cam(n)
            cams.append((rgb, c.xpos * 1000, c.xmat.reshape(3, 3).copy(), self.f[n]))
        im = pixel([a[0] for a in cams], depth)
        return cams, im, hashlib.sha256(im.tobytes()).hexdigest()
