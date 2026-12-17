"""BH-03i electronics. Advance once per 1 ms plant step, never at camera rate."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from safety import AX, Trip

from wrap import FINGERS


@dataclass(frozen=True)
class Reading:
    pressure: np.ndarray  # bounded numeric input for legacy six-channel networks
    blind: np.ndarray  # True means invalid pressure, reported at full scale


class Digitizer:
    full = 8.0
    reset = 6.0
    dwell = 30

    def __init__(self):
        self.blind = np.zeros(6, bool)
        self.low = np.zeros(6, int)

    def sample(self, raw):
        f = np.asarray(raw)
        if f.shape != (6,) or not np.isfinite(f).all():
            raise ValueError("bad touch sample")
        self.blind |= f >= self.full
        self.low = np.where(self.blind & (f <= self.reset), self.low + 1, 0)
        self.blind &= self.low < self.dwell
        return Reading(np.where(self.blind, self.full, f), self.blind.copy())

    def limit(self, request, previous, release=(False, False)):
        out = request.copy()
        for h in range(2):
            if self.blind[3 * h : 3 * h + 3].any():
                j = 24 + 4 * h
                out[j : j + 4] = previous[j : j + 4]
                if release[h]:
                    # Explicit opening may never be used to increase preload.
                    out[j + 1 : j + 4] = np.minimum(
                        previous[j + 1 : j + 4], request[j + 1 : j + 4]
                    )
        return out


class Hardware:
    """Only sense() crosses to the policy. Trip uses the independent raw channel."""

    def __init__(self, m, d):
        assert m.opt.timestep == 0.001 and m.nsensordata in (6, 12)
        assert [m.sensor(i).name for i in range(6)] == list(FINGERS)
        if m.nsensordata == 12:
            assert [m.sensor(i).name for i in range(6, 12)] == [
                f + "_tip" for f in FINGERS
            ]
        assert [m.actuator(i).name for i in (25, 26, 27, 29, 30, 31)] == [
            f + "_flex" for f in FINGERS
        ]
        self.m, self.d = m, d
        self.guard = Trip(m)
        self.adc = Digitizer()
        self.flex = m.jnt_qposadr[m.actuator_trnid[AX, 0]]
        self.max_preload = (
            0.875 * m.actuator_forcerange[AX, 1] / m.actuator_gainprm[AX, 0]
        )
        self.ms = 0
        self.peak = np.zeros(6)
        self._read()

    def _read(self):
        # Each rigid zone has its own native touch sensor. Sum analogue
        # normal loads per finger BEFORE sampling and the independent trip.
        raw = self.d.sensordata
        if raw.size == 12:
            raw = raw[:6] + raw[6:]
        self.peak = np.maximum(self.peak, raw)
        self.reading = self.adc.sample(raw)
        self.guard.check(self.d.qpos[:33], self.d.ctrl[:32], raw, self.ms)

    def sense(self):
        r = self.reading
        return (
            self.d.qpos[:33].copy(),
            r.pressure.copy(),
            self.d.ctrl[:32].copy(),
            r.blind.copy(),
        )

    def step(self, request, release=(False, False)):
        d = self.d
        if self.guard.trip is not None:
            cmd = self.guard.escape(self.ms)
        else:
            # Clip loaded flexion targets to 87.5% of static torque.
            # Do this BEFORE the blind hold, which overrides normal control.
            bounded = request.copy()
            loaded = self.reading.pressure >= 0.1
            bounded[AX[loaded]] = np.minimum(
                request[AX], d.qpos[self.flex] + self.max_preload
            )[loaded]
            cmd = self.adc.limit(bounded, d.ctrl[:32], release)
        d.ctrl[:32] = cmd
        mj.mj_step(self.m, d)
        self.ms += 1
        self._read()
        return self.guard.trip is None
