"""Absolute 1 ms deadlines. Checkpoints use actual completed integration times."""

import time

import numpy as np


class Clock:
    def __init__(self):
        self.zero = time.monotonic_ns()
        self.prev = self.lag = self.gap = self.cross = 0
        self.at = None

    def pace(self, ms):
        deadline = self.zero + ms * 1000000
        left = deadline - time.monotonic_ns()
        if left > 0:
            time.sleep(left * 1e-9)

    def tick(self, ms):
        stamp = time.monotonic_ns() - self.zero
        self.gap = max(self.gap, stamp - self.prev)
        self.prev = stamp
        self.lag = max(self.lag, stamp - ms * 1000000)
        if stamp <= 44800000000:
            self.cross = ms
        if ms == 44800:
            self.at = stamp * 1e-9
        return stamp

    def report(self, ms):
        wall = (time.monotonic_ns() - self.zero) * 1e-9
        return dict(
            sim_s=ms / 1000,
            wall_s=wall,
            rate=ms / 1000 / wall,
            max_lag_ms=self.lag / 1e6,
            max_gap_ms=self.gap / 1e6,
            sim_at_wall_44_8_s=self.cross / 1000 if wall >= 44.8 else None,
            wall_at_sim_44_8_s=self.at,
        )


def verify_ticks(path, n, stats, tape):
    ticks = np.memmap(path / "ticks.bin", "<u8", "r")
    assert len(ticks) == n and stats["sim_s"] == n / 1000
    assert stats["wall_s"] >= ticks[-1] * 1e-9
    assert stats["rate"] == n / 1000 / stats["wall_s"]
    gap = lag = motion = 0
    for start in range(0, n, 10000):
        a = ticks[start : start + 10000].astype("i8")
        periods = np.diff(a, prepend=int(ticks[start - 1]) if start else 0)
        assert periods.min() > 0
        gap = max(gap, periods.max())
        offsets = a - np.arange(start + 1, start + len(a) + 1) * 1000000
        assert offsets.min() >= 0
        lag = max(lag, offsets.max())
        q = tape[max(0, start - 1) : start + len(a), :33]
        motion += int((np.abs(np.diff(q, axis=0)).max(axis=1) > 1e-5).sum())
    assert stats["max_gap_ms"] == gap / 1e6 and stats["max_lag_ms"] == lag / 1e6
    assert stats["wall_at_sim_44_8_s"] == (ticks[44799] * 1e-9 if n >= 44800 else None)
    cross = int(np.searchsorted(ticks, 44800000000, side="right"))
    assert stats["sim_at_wall_44_8_s"] == (
        cross / 1000 if stats["wall_s"] >= 44.8 else None
    )
    return motion
