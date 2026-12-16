import numpy as np


def cloud(d):
    z = d["z"]
    f = 120 / np.tan(np.deg2rad(d["fovy"][0] / 2))
    v, u = np.indices(z.shape)
    return 1000 * (
        d["position"]
        + np.stack([(u - 159.5) * z / f, (119.5 - v) * z / f, -z], -1)
        @ d["rotation"].reshape(3, 3).T
    )
