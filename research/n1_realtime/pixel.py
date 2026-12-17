import numpy as np
from PIL import Image


def pixel(rgb, z):
    def small(a):
        return np.array(Image.fromarray(a).resize((64, 48), Image.Resampling.BILINEAR))

    return np.concatenate(
        [
            *(small(i).transpose(2, 0, 1) for i in rgb),
            np.round(small(np.clip(z.astype("f"), 0, 2)) * 127.5).astype("u1")[None],
        ],
        0,
    )
