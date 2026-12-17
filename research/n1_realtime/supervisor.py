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
    """Single physics-thread owner. Two independent workers, one latest grid slot."""

    def __init__(self, note, call=astra_cli.request):
        self.note, self.call = note, call
        self.live = {}
        self.results = queue.SimpleQueue()
        self.seq = self.epoch = 0
        self.pending = None
        self.next_try = 0
        self.lanes = {key: queue.SimpleQueue() for key in ("plan", "grid")}
        for lane in self.lanes.values():
            threading.Thread(target=self.worker, args=(lane,), daemon=True).start()

    @staticmethod
    def worker(lane):
        while (job := lane.get()) is not None:
            job()

    def invalidate(self):
        self.epoch += 1
        for _, cancel, *_ in self.live.values():
            cancel.set()
        self.drop("invalidated")
        self.next_try = 0

    def drop(self, why):
        if self.pending:
            self.note("unsent", id=self.pending[0], reason=why)
            self.pending = None

    def busy(self, lane):
        return any(x[2] == lane for x in self.live.values())

    def send(self, t, packet, kind):
        self.seq += 1
        i = self.seq
        packet = copy.deepcopy(packet)
        self.note("sample", id=i, epoch=self.epoch, kind=kind, packet=packet)
        item = (i, t, self.epoch, packet, kind, time.monotonic())
        if kind == "grid":
            self.drop("coalesced")
            self.pending = item
        else:
            assert not self.busy("plan")
            self.launch(item, "plan")

    def dispatch(self, t, phase, running):
        if not self.pending or self.busy("grid"):
            return
        if not running:
            self.drop("holding")
        elif t - self.pending[1] >= 200 or self.pending[3]["active"] != phase:
            self.drop("expired")
        else:
            self.launch(self.pending, "grid")
            self.pending = None

    def launch(self, item, lane):
        i, t, epoch, packet, kind, start = item
        cancel = threading.Event()
        events = self.results

        def notify(event):
            events.put((i, event, dict(from_sample_s=time.monotonic() - start)))

        def run():
            try:
                result = self.call(prompt(packet), SCHEMA, notify, cancel)
                result.pop("input", None)
            except Exception as err:
                result = dict(output=None, error=repr(err))
            events.put(
                (i, "returned", dict(latency_s=time.monotonic() - start, **result))
            )

        # This worker owns spawn, stdin, network, timeout and process teardown.
        self.live[i] = (i, cancel, lane, item)
        self.note("dispatch", id=i, lane=lane)
        self.lanes[lane].put(run)

    def poll(self, now):
        while True:
            try:
                i, event, data = self.results.get_nowait()
            except queue.Empty:
                return
            self.note(event, id=i, **data)
            astra_cli.log_cleanup(self.note)
            if event != "returned":
                continue
            _, cancel, lane, item = self.live.pop(i)
            _, t, epoch, packet, kind, start = item
            out = data.get("output")
            limit = 1200 if lane == "grid" else 45000
            if cancel.is_set() or self.epoch != epoch:
                reason = "superseded"
            elif not out:
                reason = "unavailable"
            elif now - t > limit or (time.monotonic() - start) * 1000 > limit:
                reason = "stale"
            else:
                yield i, out, kind, packet
                continue
            if lane == "plan" and self.epoch == epoch:
                self.next_try = now + 200
            self.note("discard", id=i, reason=reason, age_ms=now - t)

    def close(self, now):
        self.invalidate()
        until = time.monotonic() + 4
        while self.live and time.monotonic() < until:
            list(self.poll(now))
            if self.live:
                time.sleep(0.01)
        for lane in self.lanes.values():
            lane.put(None)
        for i in self.live:
            self.note("discard", id=i, reason="cleanup pending")
