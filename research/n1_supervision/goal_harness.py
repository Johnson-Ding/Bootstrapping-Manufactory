"""One bounded absolute intent per call. Only robot sensors cross the port."""

from dataclasses import dataclass

import numpy as np


def norm(x):
    return float(np.linalg.norm(x))


def rotation(v):
    t = norm(v)
    if t < 1e-12:
        return np.eye(3)
    a, b, c = np.array(v) / t
    K = np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * (K @ K)


def logrot(M):
    c = np.clip((np.trace(M) - 1) / 2, -1, 1)
    t = np.arccos(c)
    if t > np.pi - 0.00001:
        raise ValueError("replan rotation")
    return np.array([M[2, 1] - M[1, 2], M[0, 2] - M[2, 0], M[1, 0] - M[0, 1]]) * (
        0.5 if t < 1e-7 else t / (2 * np.sin(t))
    )


def cap(v, bound):
    return v * min(1.0, bound / max(norm(v), 1e-12))


@dataclass
class Sample:
    xyz: np.ndarray
    R: np.ndarray
    flex: np.ndarray
    load: np.ndarray
    blind: bool = False
    trip: str = ""
    target_ok: bool = True
