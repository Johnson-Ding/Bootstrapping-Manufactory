"""Only raw pad and tip channels. Force thresholds are for offline reporting."""

import numpy as np


def normal(sensors):
    s = np.asarray(sensors)
    assert s.shape[-1] == 24 and np.isfinite(s).all()
    return s[..., :6] + s[..., 6:12]


def adc(raw):
    return np.clip(raw, 0, 25)
