"""Non-queued Astra calls. One writer applies accepted plans at physics boundaries."""

import copy
import json
import queue
import threading
import time
from pathlib import Path

import astra_cli


def obj(**fields):
    return dict(
        type="object",
        properties=fields,
        required=list(fields),
        additionalProperties=False,
    )


def choice(*names):
    return dict(type="string", enum=list(names))


import os

SKILLS = (Path(os.environ["SRC"]) / "SKILLS.md").read_text()
OPS = [
    "acquire",
    "scrape",
    "extract",
    "seat_link",
    "brace",
    "seat_f2",
    "f1",
    "thumb",
    "present",
    "load",
    "release",
]
SCHEMA = obj(
    decision=choice("plan", "continue", "rescan", "stop"),
    steps=dict(type="array", items=choice(*OPS)),
    why=dict(type="string"),
)


def prompt(packet):
    return SKILLS + "\n" + json.dumps(packet, ensure_ascii=False, allow_nan=False)


class Bus:
    def __init__(self, note, call=astra_cli.request):
        self.note, self.call = note, call
        self.live = {}
        self.results = queue.Queue()
        self.seq = self.epoch = self.last = 0
        self.snapshots = {}

    def invalidate(self):
        self.epoch += 1
        for _, cancel, _, _ in self.live.values():
            cancel.set()

    def send(self, t, packet, kind):
        packet = copy.deepcopy(packet)
        self.seq += 1
        i, e = self.seq, self.epoch
        self.note("sample", id=i, epoch=e, kind=kind, packet=packet)
        if kind == "grid" and len(self.live) >= 2:
            self.note("unsent", id=i, reason="busy")
            return
        # Urgent observations bypass saturated periodic calls, never a FIFO.
        cancel = threading.Event()
        started = time.monotonic()

        def notify(event):
            self.note(event, id=i, from_sample_s=time.monotonic() - started)

        def run():
            try:
                result = self.call(prompt(packet), SCHEMA, notify, cancel)
                result.pop("input", None)
            except Exception as err:
                result = dict(output=None, error=repr(err))
            returned = time.monotonic()
            self.note("returned", id=i, latency_s=returned - started, **result)
            self.results.put((i, t, e, started, result.get("output")))

        th = threading.Thread(target=run)
        self.live[i] = (th, cancel, e, kind)
        self.snapshots[i] = packet
        th.start()

    def poll(self, now, wait=0):
        try:
            i, t, e, start, out = self.results.get(timeout=wait)
        except queue.Empty:
            return
        th, cancel, _, kind = self.live.pop(i)
        th.join()
        packet = self.snapshots.pop(i)
        age = time.monotonic() - start
        reason = (
            "superseded"
            if cancel.is_set() or e != self.epoch or i <= self.last
            else "stale"
            if now - t > 1200 or age > 45
            else "unavailable"
            if not out
            else ""
        )
        if reason:
            self.note("discard", id=i, reason=reason, age_ms=now - t)
            return
        self.last = i
        self.accepted = packet
        return i, out, kind

    def close(self, t):
        self.invalidate()
        while self.live:
            self.poll(t, 0.05)
