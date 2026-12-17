"""Fresh Home only. A single writer advances dynamics and records every integration."""

import argparse
import copy
import hashlib
import os
import struct
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from limits import STOP
from model import Lite, torch
from policy import Brain, Recover
from scene import mj, model, start
from servo import Servo
from snaps import Mechanism
from streams import Frames, Recorder, js
from supervisor import Bus
from timing import Clock

OUT = Path(os.environ["OUT"])
SRC = Path(os.environ["SRC"])


def digest(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def source():
    return {
        p.name: digest(p)
        for p in SRC.iterdir()
        if p.suffix == ".py" or p.name in ("run", "SKILLS.md", "CONTRACT.md")
    }


class Plant:
    def __init__(self, path, kind):
        self.path, self.kind = path, kind
        self.online = kind in ("formal", "probe", "integration")
        self.t = self.idle = 0
        self.holding = self.urgent = False
        self.m = m = model()
        assert m.opt.timestep == 0.001
        self.d = start(m)
        self.dev = Mechanism(m)
        self.frames = Frames(m)
        torch.set_num_threads(1)
        self.net = Lite()
        self.net.load_state_dict(
            torch.load(
                Path(os.environ["BASE"]).parent / "best.pt",
                weights_only=True,
                map_location="cpu",
            )
        )
        self.net.eval()
        self.buf = []
        self.image_ms = -1
        self.sha = self.cams = self.override = None
        self.visible = {}
        self.brain = Brain(
            Port(self), Servo(copy.copy(m)), "block" if kind == "recovery" else False
        )
        self.record = Recorder(path)
        if self.online:
            self.bus = Bus(self.note)
        else:
            from fault import Delayed

            self.bus = Bus(self.note, Delayed(kind))
        self.metadata = dict(
            kind=kind, online=self.online, source=source(), version=mj.__version__
        )

    def note(self, event, **data):
        self.record.put(
            dict(
                event=event,
                t=self.t,
                wall=(time.monotonic_ns() - self.clock.zero) * 1e-9,
                data=copy.deepcopy(data),
            )
        )

    def invalidate(self):
        self.override = None
        self.urgent = True
        self.bus.invalidate()

    def future(self):
        b = self.brain
        return b.tasks[int(b.executing) + len(b.plan) :]

    def poll(self):
        b = self.brain
        for i, out, kind, obs in self.bus.poll(self.t):
            decision = out.get("decision")
            if kind == "grid":
                if (
                    self.holding
                    or obs["active"] != b.phase
                    or obs["history"] != b.history
                ):
                    self.note("discard", id=i, reason="phase ended")
                elif decision in ("stop", "rescan"):
                    self.note("override", id=i, value=out)
                    self.override = decision
                else:
                    self.note("monitored", id=i, decision=decision)
                continue
            steps = self.future()
            plan = out.get("steps", [])
            if obs["pending"] != steps or decision != "plan" or not 1 <= len(plan) <= 5:
                self.note("reject", id=i, steps=plan)
                self.bus.next_try = self.t + 200
                continue
            order = steps.copy()
            if "thumb" in plan and "f1" in steps and "thumb" in steps:
                j = steps.index("f1")
                if plan.index("thumb") == j:
                    order[j : j + 2] = ["thumb", "f1"]
            if plan != order[: len(plan)]:
                self.note("reject", id=i, steps=plan)
                self.bus.next_try = self.t + 200
                continue
            b.tasks[-len(order) :] = order
            b.plan.extend(plan)
            self.urgent = False
            self.note("committed", id=i, steps=plan, remaining=b.plan)

    def supervise(self, o):
        b, bus = self.brain, self.bus
        b.last = o
        self.poll()
        if self.t and self.t % 200 == 0:
            packet = dict(b.packet(self.holding), request="grid")
            self.note("grid", image_ms=o.image_ms, load=o.load, held=b.held)
            bus.send(self.t, packet, "grid")
        fresh = o.image_ms >= 0 and self.t - o.image_ms <= 400
        if fresh and (not self.urgent or self.holding) and not self.override:
            if (
                not bus.busy("plan")
                and self.t >= bus.next_try
                and self.future()
                and len(b.plan) <= 4
            ):
                kind = (
                    ("recover" if self.urgent else "idle") if self.holding else "renew"
                )
                packet = dict(b.packet(True), pending=self.future(), request=kind)
                bus.send(self.t, packet, kind)
        bus.dispatch(self.t, b.phase, fresh and not (self.holding or self.urgent))

    def decide(self):
        b = self.brain
        self.holding = True
        self.note("hold", phase=b.phase)
        while not b.plan:
            # Home holds key controls. Later waits keep the last wrist targets
            # and maintain grip with live feedback.
            o = b.last
            u = b.s.tick(o.q, o.load, 35, o.residual) if b.s.target else b.s.u.copy()
            b.last = self.advance(u)
            if b.held and (
                b.last.load.max() >= STOP or any(not b.contact(k) for k in b.held)
            ):
                try:
                    self.note("resume", phase="reflex")
                    self.holding = False
                    b.recover("unsafe hold")
                except Recover as fault:
                    self.note("retreat_failed", reason=str(fault))
                self.holding = True
                self.note("hold", phase=b.phase)
        self.holding = False
        self.note("resume", phase=b.phase)
        return b.plan

    @torch.inference_mode()
    def observe(self):
        if self.t % 200 == 0:
            self.frames.submit(self.t, self.m, self.d, self.note)
        while not self.frames.done.empty():
            result = self.frames.done.get_nowait()
            if isinstance(result, BaseException):
                raise result
            self.image_ms, self.cams, im, self.sha, self.visible = result
            self.image = torch.from_numpy(im[None])
            self.note("camera", image_ms=self.image_ms, frame=self.sha)
        q = self.d.qpos[:33].copy()
        a = self.d.sensordata
        f = np.clip(a[:6] + a[6:12], 0, 25)
        self.buf = (self.buf + [np.concatenate([q, f]).astype("f")])[-9:]
        seq = np.stack([self.buf[0]] * (9 - len(self.buf)) + self.buf)
        residual = (
            self.net(self.image, torch.from_numpy(seq[None]))[0, :3].numpy()
            if self.image_ms >= 0
            else np.zeros(3)
        )
        residual = np.clip(residual * 0.001, -0.0025, 0.0025)
        self.note("system0", image=self.image_ms, residual=residual, load=f)
        return SimpleNamespace(
            q=q,
            load=f.reshape(2, 3),
            cams=self.cams,
            visible=self.visible,
            image_ms=self.image_ms,
            sha=self.sha,
            residual=residual,
            ms=self.t,
            receipts=list(self.dev.lock),
        )

    def advance(self, u):
        self.d.ctrl[:] = u
        d = self.d
        states, ticks = bytearray(), bytearray()
        ctrl = u.tobytes()
        for _ in range(10):
            self.clock.pace(self.t + 1)
            self.dev.tick(d, self.t)
            mj.mj_step(self.m, d)
            self.t += 1
            ticks.extend(struct.pack("<Q", self.clock.tick(self.t)))
            states.extend(d.qpos.tobytes())
            states.extend(ctrl)
        self.record.put((states, ticks))
        if self.holding:
            self.idle += 10
        if abs(d.time - self.t * 0.001) > 1e-6 or d.warning.number.any():
            raise RuntimeError("physics")
        o = self.observe()
        self.supervise(o)
        if self.record.cancel.is_set():
            raise KeyboardInterrupt
        if self.kind == "probe" and self.t >= 45000:
            raise StopIteration
        return o

    def episode(self):
        sys.setswitchinterval(0.001)
        self.clock = Clock()
        self.note("home", zero_ns=self.clock.zero, **self.metadata)
        self.status = "failed"
        try:
            self.status = self.brain.run({"recovery": "extract"}.get(self.kind))
        except StopIteration:
            self.status = "probe"
        except KeyboardInterrupt:
            self.status = "cancelled"
        except BaseException as e:
            self.error = e
            self.note("fault", error=repr(e))
        finally:
            self.note(
                "clock",
                idle_ms=self.idle,
                active_ms=self.t - self.idle,
                **self.clock.report(self.t),
            )

    def close(self):
        self.bus.close(self.t)
        import astra_cli

        astra_cli.log_cleanup(self.note)
        self.note("end", status=self.status, snaps=self.dev.events)
        self.record.close()
        (self.path / "seal.json").write_text(
            js(
                dict(
                    tip=self.record.head,
                    files={
                        n: digest(self.path / n)
                        for n in ("journal.jsonl", "states.bin", "ticks.bin")
                    },
                )
            )
        )


class Port:
    def __init__(self, a):
        self.note, self.advance, self.observe, self.invalidate, self.decide = (
            a.note,
            a.advance,
            a.observe,
            a.invalidate,
            a.decide,
        )
        self._override = lambda: a.override

    @property
    def override(self):
        return self._override()


def run(kind, label):
    if (
        not __debug__
        or not label.isidentifier()
        or (kind == "formal") != (label in {f"round{i}" for i in range(1, 6)})
    ):
        raise ValueError("bad label")
    if (kind == "formal") != (OUT.name == "formal_five"):
        raise ValueError("formal requires batch directory")
    path = OUT / label
    path.mkdir()
    a = Plant(path, kind)
    worker = threading.Thread(target=a.episode)
    worker.start()
    try:
        a.frames.render(worker)
    finally:
        a.record.cancel.set()
        worker.join()
        a.close()
    if hasattr(a, "error"):
        raise a.error


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument(
        "kind", choices=["formal", "dev", "recovery", "probe", "integration"]
    )
    p.add_argument("label")
    args = p.parse_args()
    run(args.kind, args.label)
