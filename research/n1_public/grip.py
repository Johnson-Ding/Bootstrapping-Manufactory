"""Clock-only position targets and one-way execution recorder."""

import numpy as np
import mujoco as mj
from .protocol import STEPS, episode, snapshot, plant


def command(ms, mode):
    q = np.zeros(14)
    a = 0.055 * (1 - np.cos(np.pi * np.clip((ms - 500) / 600, 0, 1)))
    q[0:2] = [-a, a]
    closure = np.interp(
        ms, [100, 320, 1150, 1320], [0, 1, 1, 0 if mode == "release" else 1]
    )
    q[4:7] = closure * np.array([0.060, 0.060, 0.066])
    return q


def run(folder, mode):
    """Run an explicitly requested scripted fixture, returning only a receipt."""
    if mode not in ("hold", "release"):
        raise ValueError("unknown script")
    model, data = plant()
    rec = episode.Recorder(folder, snapshot(mode))
    ms = 0
    try:
        for ms in range(1, STEPS + 1):
            data.ctrl[:] = command(ms - 1, mode)
            mj.mj_step(model, data)
            rec.note(ms, "control", ctrl=data.ctrl.tolist(), qpos=data.qpos.tolist())
    except BaseException as exc:
        rec.close(
            ms,
            "user_abort" if isinstance(exc, KeyboardInterrupt) else "infrastructure",
            type(exc).__name__,
        )
        raise
    return rec.close(ms, "completed", "script exhausted")
