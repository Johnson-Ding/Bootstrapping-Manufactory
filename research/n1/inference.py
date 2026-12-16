"""Simulation-only M4 Lite residual inference. No implicit checkpoint downloads."""

from pathlib import Path
from hashlib import sha256
from io import BytesIO

import numpy as np
from PIL import Image
import torch

from .model import Lite
from .pressure import adc, normal

DIGEST = "c8945b093cff5ff202ba7cda80121cc0cd3a89e4c08d173168f7c5b02fc203ca"


def load():
    data = Path(__file__).with_name("lite.npz").read_bytes()
    if sha256(data).hexdigest() != DIGEST:
        raise ValueError("checkpoint mismatch")
    net = Lite()
    with np.load(BytesIO(data), allow_pickle=False) as z:
        net.load_state_dict({k: torch.from_numpy(z[k]) for k in z.files}, strict=True)
    return net.eval()


def pixels(rgb, z):
    if (
        rgb.shape != (3, 240, 320, 3)
        or rgb.dtype != np.uint8
        or z.shape != (240, 320)
        or not np.isfinite(z).all()
    ):
        raise ValueError("expected head, right and left RGB plus head depth in metres")

    def small(a):
        return np.array(Image.fromarray(a).resize((64, 48), Image.Resampling.BILINEAR))

    return np.concatenate(
        [
            *(small(i).transpose(2, 0, 1) for i in rgb),
            np.round(small(np.clip(z.astype("f"), 0, 2)) * 127.5).astype("u1")[None],
        ],
        0,
    )


class Residual:
    """Use a fresh instance per episode and input mode."""

    def __init__(self, mode):
        if mode not in ("vision", "fusion25"):
            raise ValueError("mode")
        self._mode = mode
        self.net = load()
        self.history = []

    @torch.inference_mode()
    def predict(self, rgb, depth, joints, raw=None):
        if np.shape(joints) != (33,) or not np.isfinite(joints).all():
            raise ValueError("expected 33 robot coordinates")
        if self._mode == "vision":
            f = np.zeros(6)
        else:
            if np.shape(raw) != (24,) or not np.isfinite(raw).all():
                raise ValueError("expected 24 channels")
            f = adc(normal(raw))
        x = pixels(rgb, depth)
        self.history = (self.history + [np.r_[joints, f].astype("f")])[-9:]
        window = np.stack([self.history[0]] * (9 - len(self.history)) + self.history)
        out = self.net(torch.from_numpy(x[None]), torch.from_numpy(window[None]))[
            0
        ].numpy()
        if not np.isfinite(out).all():
            raise ValueError("nonfinite output")
        return out[:3] * 0.001


def trim(f, prev, load, v, *, balanced=False, side="right", flex=None):
    """Apply only during closure. Pass Session adapter balanced flag, measured flex and masked loads per hand."""
    residual = np.clip(v, -0.0025, 0.0025)
    balanced = balanced and side == "right"
    target = 3.0
    if balanced:
        if flex is None:
            raise ValueError("balanced closure requires measured flex")
        diff = np.mean(flex[:2]) - flex[2]
        target = np.array([1.5, 1.5, 3.0 + np.clip(12 * diff, -1.2, 0)])
    delta = np.clip(0.0015 * (target - load) + residual, -0.006, 0.003)
    cmd = np.where(
        load > 0.10,
        np.minimum(0.19, prev + delta),
        np.clip(f + residual, prev, prev + 0.006),
    )
    if balanced:
        paired = 0.028 - np.clip(0.20 * diff, -0.008, 0.012)
        cap = flex + np.array([paired, paired, 0.056])
        cmd = np.minimum(cmd, np.maximum(prev - 0.006, cap))
    return np.clip(cmd, -0.25, 0.32)


if __name__ == "__main__":
    rgb = np.zeros((3, 240, 320, 3), np.uint8)
    for mode in ("vision", "fusion25"):
        result = Residual(mode).predict(
            rgb, np.ones((240, 320)), np.zeros(33), np.ones(24)
        )
        print(mode, "synthetic residual (rad)", result.tolist())
