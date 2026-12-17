"""Fresh Home only. A single writer advances dynamics and records every integration."""

import argparse
import copy
import hashlib
import json
import os
import threading
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from model import Lite, torch
from optics import Camera
from policy import Brain
from scene import mj, model, start
from servo import Servo
from snaps import Mechanism
from supervisor import Bus

OUT = Path(os.environ["OUT"])
SRC = Path(os.environ["SRC"])


def js(x):
    return json.dumps(
        x,
        sort_keys=True,
        ensure_ascii=False,
        allow_nan=False,
        default=lambda v: np.asarray(v).tolist(),
    )


def digest(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def files(path):
    return {
        p.name: digest(p)
        for p in path.iterdir()
        if p.is_file() and p.name != "seal.json"
    }


def source():
    return {
        p.name: digest(p)
        for p in SRC.iterdir()
        if p.suffix == ".py" or p.name in ("run", "SKILLS.md", "CONTRACT.md")
    }


def test_planner(prompt, schema, notify, cancel):
    """Deterministic high-level test double, accepted only in offline development."""
    packet = json.loads(prompt.splitlines()[-1])
    answer = dict(
        decision="plan" if packet["idle"] else "continue",
        steps=packet["pending"][:3] if packet["idle"] else [],
        why="development",
    )
    return dict(source="test_double", output=answer)


class Plant:
    def __init__(self, path, kind, online):
        self.path = path
        self.epoch = time.monotonic()
        self.t = 0
        self.kind = kind
        self.online = online
        self.m = m = model()
        self.d = start(m)
        self.dev = Mechanism(m)
        self.camera = Camera(m)
        torch.set_num_threads(1)
        self.net = Lite()
        self.net.load_state_dict(
            torch.load(OUT / "best.pt", weights_only=True, map_location="cpu")
        )
        self.net.eval()
        self.buf = []
        self.image_ms = -1
        self.override = None
        self.log = (path / "journal.jsonl").open("x")
        self.tape = (path / "states.bin").open("xb")
        self.lock = threading.Lock()
        self.head = uuid.uuid4().hex
        self.bus = (
            Bus(self.note)
            if online
            else Bus(self.note, test_planner)
            if kind == "dev"
            else None
        )
        self.note(
            "home", kind=kind, online=online, source=source(), version=mj.__version__
        )

    def note(self, event, **data):
        with self.lock:
            row = js(
                dict(
                    event=event,
                    t=self.t,
                    wall=time.monotonic() - self.epoch,
                    prev=self.head,
                    data=data,
                )
            )
            self.log.write(row + "\n")
            self.head = hashlib.sha256(row.encode()).hexdigest()
            if event in (
                "boundary",
                "recover",
                "alternate",
                "visual",
                "committed",
                "skill",
                "end",
            ):
                print(self.t, event, js(data), flush=True)
                self.log.flush()

    def invalidate(self):
        self.override = None
        if self.bus:
            self.bus.invalidate()

    def poll(self, wait=0):
        result = self.bus.poll(self.t, wait)
        if result:
            i, out, kind = result
            if kind == "grid" and self.bus.accepted["active"] != self.brain.phase:
                self.note("discard", id=i, reason="phase ended")
                return
            if kind == "grid" and out.get("decision") in ("stop", "rescan"):
                self.note("override", id=i, value=out)
                self.override = out["decision"]
            elif kind == "idle" and out.get("decision") == "plan":
                plan = out.get("steps", [])
                steps = self.brain.tasks
                if (
                    "thumb" in plan
                    and "f1" in steps
                    and "thumb" in steps
                    and steps.index("f1") < steps.index("thumb")
                    and plan.index("thumb") == steps.index("f1")
                ):
                    steps = steps.copy()
                    j = steps.index("f1")
                    steps[j : j + 2] = ["thumb", "f1"]
                if plan and plan == steps[: len(plan)]:
                    self.brain.tasks = steps
                    self.note("committed", id=i, steps=plan)
                    return plan
                self.note("reject", id=i, steps=plan)
            elif kind == "grid":
                self.note("monitored", id=i, decision=out.get("decision"))

    def decide(self):
        if not self.bus:
            return self.brain.tasks[:3]
        self.invalidate()
        while True:
            self.check()
            self.bus.send(self.t, self.brain.packet(True), "idle")
            while self.bus.live:
                self.check()
                plan = self.poll(0.05)
                if plan:
                    return plan

    def check(self):
        if (self.path / "CANCEL").exists():
            raise KeyboardInterrupt

    @torch.inference_mode()
    def observe(self):
        if self.t % 200 == 0:
            self.cams, im, self.sha = self.camera.capture(self.d)
            self.image = torch.from_numpy(im[None])
            self.image_ms = self.t
        q = self.d.qpos[:33].copy()
        a = self.d.sensordata
        f = np.clip(a[:6] + a[6:12], 0, 25)
        self.buf = (self.buf + [np.concatenate([q, f]).astype("f")])[-9:]
        seq = np.stack([self.buf[0]] * (9 - len(self.buf)) + self.buf)
        residual = self.net(self.image, torch.from_numpy(seq[None]))[0, :3].numpy()
        residual = np.clip(residual * 0.001, -0.0025, 0.0025)
        self.note("system0", image=self.image_ms, residual=residual, load=f)
        return SimpleNamespace(
            q=q,
            load=f.reshape(2, 3),
            cams=self.cams,
            image_ms=self.image_ms,
            sha=self.sha,
            residual=residual,
            ms=self.t,
            receipts=list(self.dev.lock),
        )

    def advance(self, u):
        self.d.ctrl[:] = u
        d = self.d
        for _ in range(10):
            self.dev.tick(d, self.t)
            mj.mj_step(self.m, d)
            self.t += 1
            self.tape.write(d.qpos.tobytes() + u.tobytes())
        if abs(d.time - self.t * 0.001) > 1e-6 or d.warning.number.any():
            raise RuntimeError("physics")
        o = self.observe()
        if self.t % 200 == 0:
            self.check()
            self.brain.last = o
            packet = self.brain.packet(False)
            self.note("grid", packet=packet)
            if self.bus:
                while len(self.bus.live) >= 2:
                    self.check()
                    self.poll(0.05)
                self.bus.send(self.t, packet, "grid")
        if self.bus:
            self.poll()
        if self.kind == "smoke" and self.t == 600:
            raise StopIteration
        return o

    def close(self, status):
        if self.bus:
            self.bus.close(self.t)
        self.camera.r.close()
        self.note("end", status=status, snaps=self.dev.events)
        self.log.close()
        self.tape.close()
        (self.path / "seal.json").write_text(
            js(dict(tip=self.head, files=files(self.path)))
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


def run(kind, label, online):
    if (
        (kind == "formal") != (label == "formal")
        or not __debug__
        or not label.isidentifier()
    ):
        raise ValueError("bad label")
    path = OUT / label
    path.mkdir()
    a = Plant(path, kind, online)
    status = "failed"
    try:
        a.brain = Brain(
            Port(a), Servo(copy.copy(a.m)), "block" if kind == "recovery" else False
        )
        status = a.brain.run({"recovery": "extract", "smoke": "acquire"}.get(kind))
    except StopIteration:
        status = "smoke"
    except KeyboardInterrupt:
        status = "cancelled"
    finally:
        a.close(status)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("kind", choices=["formal", "dev", "recovery", "smoke"])
    p.add_argument("label")
    p.add_argument("--astra", action="store_true")
    args = p.parse_args()
    run(args.kind, args.label, args.astra or args.kind == "formal")
