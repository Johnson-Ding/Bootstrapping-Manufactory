"""Only the simulation loop commits plan changes. Wall and simulation clocks never mix."""

import argparse
import gzip
import hashlib
import json
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

import pad_fixture
from policy import World, validate
from servo import Abort, Servo
from station import Plant
from supervisor import Bus


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def frozen():
    freeze = Path("SHA256SUMS")
    if not freeze.exists():
        raise RuntimeError("missing freeze")
    for line in freeze.read_text().splitlines():
        h, name = line.split(maxsplit=1)
        if digest(Path(name)) != h:
            raise RuntimeError("freeze changed " + name)
    return digest(freeze)


def encode(x):
    return json.dumps(
        x, default=lambda v: v.tolist(), allow_nan=False, ensure_ascii=False
    )


class Tape:
    def __init__(self, folder, p):
        self.p = p
        self.folder = folder
        self.start = time.monotonic()
        self.lock = threading.Lock()
        self.f = (folder / "events.jsonl").open("x")
        self.rows = gzip.open(folder / "controls.gz", "xb", compresslevel=1)
        self.blocked = 0.0
        self.last = 0

    def note(self, event, **kw):
        with self.lock:
            entry = dict(
                event=event, ms=self.p.ms, wall=time.monotonic() - self.start, **kw
            )
            self.f.write(encode(entry) + "\n")
            if event != "cycle":
                self.f.flush()

    def append(self):
        d = self.p.d
        self.rows.write(
            d.ctrl.astype("<f8").tobytes() + hashlib.sha256(d.qpos.tobytes()).digest()
        )
        self.last += 1


class Session:
    def __init__(self, p, tape, call=None):
        self.p, self.tape = p, tape
        self.note = tape.note
        self.servo = Servo(p, self.note)
        self.world = World(p.mode)
        self.bus = Bus(self.note, call) if call else Bus(self.note)
        self.steps = deque()
        self.lease = 0
        self.stop = False
        self.owner = None
        self.alert = None
        self.anomalies = 0
        self.last_frame = -1
        self.command_count = 0
        self.grid_at = -1

    def sample(self, kind):
        self.capture()
        if self.p.ms % 200 == 0 and self.grid_at != self.p.ms:
            self.grid_at = self.p.ms
            self.note("grid", source=kind)
        self.bus.send(self.p.ms, self.world.packet(self.servo, self.steps), kind)

    def capture(self):
        if self.last_frame != self.p.ms:
            self.world.update(self.p.capture())
            self.last_frame = self.p.ms

    def revoke(self):
        self.bus.invalidate()
        self.servo.brake()
        self.steps.clear()
        self.lease = 0

    def fault(self, reason, held):
        now = time.monotonic()
        self.anomalies += 1
        self.alert = now
        failed = self.servo.active
        self.note("anomaly", reason=reason, failed=failed)
        self.revoke()
        self.note("protected", latency_s=time.monotonic() - now)
        if failed:
            self.world.history.append(dict(failed=failed))
        self.world.failure(reason, held)
        self.last_frame = -1
        self.sample("urgent")
        if reason.startswith("overload_"):

            def record():
                self.tape.append()
                if self.p.ms % 200 == 0:
                    self.sample("grid")

            side = reason.split("_")[1]
            ok = self.servo.unload(side, record)
            self.servo.support.discard(side)
            self.world.history.append(
                "pressure_cleared" if ok else "residual_pressure_reinspect"
            )
            self.last_frame = -1
            # An unload changes the observation. Supersede any old response.
            self.bus.invalidate()
            self.sample("post_unload")

    def apply(self, result):
        i, out, kind = result
        decision = out.get("decision")
        steps = out.get("steps")
        if (
            not isinstance(steps, list)
            or len(steps) > 5
            or bool(steps) != (decision == "replace")
        ):
            raise Abort("bad_reply")
        for a in steps:
            validate(a)
        if decision == "replace" and kind == "grid" and hasattr(self.bus, "accepted"):
            old = self.bus.accepted
            for a in steps:
                h = a["hand"]
                dx = self.p.hands()[h].xyz - old["hands"][h]["xyz"]
                if np.linalg.norm(dx) > 15 or old["held"] != self.servo.held:
                    self.note("discard", id=i, reason="scene_changed")
                    return
        if decision == "finish":
            if not self.world.ready() or self.servo.active or self.steps:
                raise Abort("premature_finish")
            self.stop = True
        elif decision == "replace":
            self.revoke()
            self.steps.extend(steps)
            self.owner = i
        elif decision == "stop":
            self.revoke()
        elif decision != "continue" or not (self.steps or self.servo.active):
            raise Abort("idle_or_invalid")
        # Cap open-loop time even if periodic delivery or the model stalls.
        self.lease = self.p.ms + 1200
        self.note(
            "committed",
            id=i,
            decision=decision,
            epoch=self.bus.epoch,
            response_s=time.monotonic() - self.alert if self.alert else None,
        )
        self.alert = None

    def wait(self):
        t = time.monotonic()
        if not any(e == self.bus.epoch for _, _, e, _ in self.bus.live.values()):
            self.sample("plan" if self.servo.active is None else "renew")
        result = self.bus.poll(self.p.ms, 0.05)
        self.tape.blocked += time.monotonic() - t
        return result

    def control(self):
        p, c = self.p, self.servo
        # Never queue sampled frames. If both workers are occupied, reserve a slot
        # before crossing the next sample instant. The protective path bypasses this.
        if p.ms % 200 == 199 and len(self.bus.live) >= 2:
            before = time.monotonic()
            self.note("capacity_wait")
            while len(self.bus.live) >= 2:
                result = self.bus.poll(p.ms, 0.05)
                if result:
                    break
            elapsed = time.monotonic() - before
            self.tape.blocked += elapsed
            self.note("capacity_available", duration_s=elapsed)
            if result:
                self.apply(result)
                return
        if not c.active:
            a = self.steps.popleft()
            self.world.check(a)
            self.command_count += 1
            self.note("dispatch", id=self.owner, action=a)
            if a["op"] == "install":
                event = pad_fixture.record(p.m, p.d, self.tape.folder / "pad.npz")
                self.note("assist", record=event)
                self.world.completed(a, c.held)
                self.last_frame = -1
                self.revoke()
                self.sample("post_install")
                return
            c.begin(a, self.world.points)
        first = p.ms == c.start
        ctrl = c.tick()
        p.step(ctrl)
        if first:
            self.note("effective", id=self.owner, action=c.active)
        self.tape.append()
        c.guard()
        grid = p.ms % 200 == 0
        boundary = c.near >= c.duration and c.idx == 10
        if grid or boundary:
            self.capture()
            a = c.active
            c.check_view(self.world.points)
            if boundary and c.done(self.world.o):
                self.note("action_end", action=a)
                self.world.completed(a, c.held)
                # Prior observation belongs to a different action. No late rewrite.
                self.bus.invalidate()
            if grid:
                self.sample("grid")

    def run(self, dev_ms=None):
        if dev_ms is None and self.tape.folder.name != "formal":
            raise ValueError("formal requires a fresh dedicated directory")
        self.sample("home")
        while not self.stop:
            if dev_ms is not None and self.p.ms >= dev_ms:
                return "development_cut"
            held = self.servo.held.copy()
            try:
                waiting = (
                    not (self.steps or self.servo.active) or self.p.ms >= self.lease
                )
                result = self.wait() if waiting else self.bus.poll(self.p.ms)
                if result:
                    self.apply(result)
                    continue
                if not waiting:
                    self.control()
            except (Abort, ValueError) as exc:
                self.fault(str(exc), held)
        return "completion_claim"


def execute(folder, mode, dev_ms=None, call=None):
    freeze = frozen()
    folder.mkdir()
    p = Plant(mode)
    t = Tape(folder, p)
    try:
        s = Session(p, t, call)
        t.note(
            "start",
            mode=mode,
            freeze=freeze,
            development=dev_ms is not None,
            factor=s.servo.limits.factor if mode == "fusion25" else None,
        )
        why = s.run(dev_ms)
        assert t.last == p.ms and frozen() == freeze
        t.note(
            "end",
            reason=why,
            actions=s.command_count,
            anomalies=s.anomalies,
            recoveries=s.world.recovered,
            blocked_s=t.blocked,
        )
    finally:
        if "s" in locals():
            s.bus.close(p.ms)
        p.renderer.close()
        t.rows.close()
        t.f.close()
    with (folder / "seal.json").open("x") as f:
        f.write(
            encode(
                {x.name: digest(x) for x in folder.iterdir() if x.name != "seal.json"}
            )
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["smoke", "formal"])
    parser.add_argument("--mode", choices=["fusion25", "vision"], default="fusion25")
    args = parser.parse_args()
    if args.command == "formal":
        execute(Path("formal"), args.mode)
    else:
        root = Path(".scratch") / ("smoke-" + str(time.time_ns()))
        print(root)
        execute(root, args.mode, 400)
