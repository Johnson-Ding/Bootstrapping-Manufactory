"""Main-thread GL and background I/O. No plant writes outside the controller."""

import copy
import hashlib
import json
import queue
import threading
import uuid

import mujoco as mj
import numpy as np

from optics import COLORS, Camera, locate


def js(x):
    return json.dumps(
        x,
        sort_keys=True,
        ensure_ascii=False,
        allow_nan=False,
        default=lambda v: np.asarray(v).tolist(),
    )


class Recorder:
    def __init__(self, path):
        self.path = path
        self.head = uuid.uuid4().hex
        self.queue = queue.SimpleQueue()
        self.error = None
        self.cancel = threading.Event()
        self.worker = threading.Thread(target=self.write)
        self.worker.start()

    def put(self, row):
        if self.error:
            raise self.error
        if self.queue.qsize() >= 30000:
            raise BufferError("recorder unavailable")
        self.queue.put(row)

    def write(self):
        try:
            with (
                (self.path / "journal.jsonl").open("x") as log,
                (self.path / "states.bin").open("xb") as tape,
                (self.path / "ticks.bin").open("xb") as ticks,
            ):
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    if isinstance(item, tuple):
                        tape.write(item[0])
                        ticks.write(item[1])
                        continue
                    row = js(dict(item, prev=self.head))
                    log.write(row + "\n")
                    self.head = hashlib.sha256(row.encode()).hexdigest()
                    if item["event"] in ("grid", "boundary", "end"):
                        log.flush()
                        if (self.path / "CANCEL").exists():
                            self.cancel.set()
                    if item["event"] in (
                        "skill",
                        "boundary",
                        "committed",
                        "recover",
                        "clock",
                    ):
                        print(item["t"], item["event"], js(item["data"]), flush=True)
        except BaseException as exc:
            self.error = exc

    def close(self):
        self.queue.put(None)
        self.worker.join()
        if self.error:
            raise self.error


class Frames:
    def __init__(self, model):
        self.model = copy.copy(model)
        self.camera = Camera(self.model)
        self.jobs = queue.Queue(1)
        self.done = queue.SimpleQueue()
        self.pool = queue.SimpleQueue()
        for _ in range(3):
            self.pool.put(mj.MjData(self.model))

    def submit(self, ms, model, data, note):
        if self.jobs.full():
            try:
                t, old = self.jobs.get_nowait()
            except queue.Empty:
                pass
            else:
                self.pool.put(old)
                note("camera_drop", image_ms=t)
        buf = self.pool.get_nowait()
        mj.mj_copyData(buf, model, data)
        self.jobs.put_nowait((ms, buf))

    def render(self, worker):
        try:
            while worker.is_alive():
                try:
                    t, d = self.jobs.get(timeout=0.05)
                except queue.Empty:
                    continue
                try:
                    cams, im, sha = self.camera.capture(d)
                    visible = {}
                    for name, z in dict(
                        knife=928.7,
                        print=924.7,
                        palm=860.2,
                        f1=846.2,
                        thumb=846.2,
                        block=820.2,
                    ).items():
                        point = locate(cams[0], COLORS[name], z)
                        if point is not None:
                            visible[name] = point.round(1).tolist()
                    self.done.put((t, cams, im, sha, visible))
                except BaseException as err:
                    self.done.put(err)
                    break
                finally:
                    self.pool.put(d)
        finally:
            self.camera.r.close()
