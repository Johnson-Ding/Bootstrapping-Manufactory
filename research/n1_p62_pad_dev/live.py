"""Shared N1 entry. Nothing starts on import. --probe never advances physics."""

import argparse
import hashlib
import json
import os
import select
import signal
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import run as frozen
from core import Latest, Recorder, digest, js, publish
from nail_model import load, mj, serial, stamp
from pressure import adc, normal

from brain import Brain
from whole import BodyIK
from perception import observe
from runtime import Session

ROOT = Path(__file__).resolve().parent
C = ROOT.parent / "bh03i_vision_only/corrected"
F = ROOT.parent / "n1_fusion25"


def verify(mode, seed, limit_ms=None, wall_s=None):
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        expected, name = line.split(maxsplit=1)
        if digest(ROOT / name) != expected:
            raise RuntimeError("N1 v3.3.0 dependency changed: " + name)
    v2 = json.loads((C / "protocol.json").read_text())
    fusion = json.loads((F / "protocol.json").read_text())
    for path, expected in {**v2["files"], **fusion["files"]}.items():
        if digest(Path(path)) != expected:
            raise RuntimeError("frozen dependency changed: " + path)
    files = [
        C / "protocol.json",
        F / "protocol.json",
        C / "run.py",
        C / "core.py",
        F / "pressure.py",
        F / "sense25.py",
        ROOT.parent / "bh03i/goal_live.py",
        ROOT.parent / "bh03i/retest.py",
        ROOT / "env.sh",
        ROOT / "SHA256SUMS",
        ROOT / "CONTRACT.md",
        *ROOT.glob("*.py"),
    ]
    v2["files"].update({str(p): digest(p) for p in files})
    v2.update(
        version="3.3-pad-dev", pad_install="program", mode=mode, seed=seed, budget={"limit_ms": limit_ms, "wall_s": wall_s}
    )
    return v2


class Camera(threading.Thread):
    def __init__(self, m):
        super().__init__(daemon=True)
        self.m = m
        self.inbox = Latest()
        self.latest = self.fault = None
        self.ready = threading.Event()
        self.seconds = 0.0
        self.frames = 0

    def run(self):
        try:
            m = self.m
            d = mj.MjData(m)
            opt = mj.MjvOption()
            opt.geomgroup[3] = 0
            opt.sitegroup[:] = 0
            with mj.Renderer(m, 240, 320, max_geom=3000) as r:
                while True:
                    item = self.inbox.q.get()
                    if item is None:
                        return
                    start = time.monotonic()
                    ms, q, hands = item
                    d.qpos[:] = q
                    mj.mj_forward(m, d)
                    imgs = []
                    for name in ("head", "right", "left"):
                        r.update_scene(d, camera=name, scene_option=opt)
                        r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
                        imgs.append(r.render().copy())
                        if name == "head":
                            r.enable_depth_rendering()
                            z = r.render().copy()
                            r.disable_depth_rendering()
                    imgs = np.stack(imgs)

                    def calibration(name):
                        return {
                            "position": d.cam(name).xpos.copy(),
                            "rotation": d.cam(name).xmat.copy(),
                            "fovy": m.cam(name).fovy.copy(),
                        }

                    wrists = {name: calibration(name) for name in ("right", "left")}
                    sha = hashlib.sha256(imgs.tobytes() + z.tobytes()).hexdigest()
                    obs = observe(ms, hands, imgs, z, calibration("head"), sha, wrists)
                    self.latest = (obs, imgs, z)
                    self.seconds += time.monotonic() - start
                    self.frames += 1
                    self.ready.set()
        except BaseException as exc:  # noqa: BLE001 - relay thread failures to the main loop
            self.fault = exc
            self.ready.set()


class Plant(frozen.Plant):
    def __init__(self, m, rec, mode, proto):
        if mode not in ("vision", "fusion25") or mode != proto["mode"]:
            raise ValueError("mode")
        self.mode, self.rec, self.m = mode, rec, m
        self.d = d = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        mj.mj_forward(m, d)
        if (
            stamp(m) != proto["model"]
            or hashlib.sha256(np.r_[d.qpos, d.qvel, d.ctrl].tobytes()).hexdigest() != proto["home"]
        ):
            raise RuntimeError("model or Home mismatch")
        self.ids = {
            s: [m.joint(f"{s}_arm_{i}").qposadr[0] for i in range(7)] for s in ("right", "left")
        }
        self.flex = {
            s: [m.actuator(f"{s}_{f}_flex").id for f in ("f1", "f2", "thumb")] for s in self.ids
        }
        self.fidx = {s: m.jnt_qposadr[m.actuator_trnid[self.flex[s], 0]] for s in self.ids}
        self.ctrl = d.ctrl
        self.steps = 0
        self.cached = self.last = -1
        self.net = frozen.live.Controller()
        self.net.m.register_forward_pre_hook(self.check)
        self.camera = Camera(m)

    @property
    def fault(self):
        return self.camera.fault

    @property
    def latest(self):
        frame = self.camera.latest
        return frame[0] if frame else None

    def capture(self):
        if self.last != self.steps:
            hands = {s: self.read(s) for s in self.ids}
            self.camera.inbox.offer((self.steps, self.d.qpos.copy(), hands))
            self.last = self.steps

    def wait(self):
        self.camera.ready.wait(0.02)
        self.camera.ready.clear()

    def channels(self):
        if self.mode == "vision":
            return np.zeros(6)
        return adc(normal(self.d.sensordata))

    def read(self, side):
        s = super().read(side)
        s.load = self.channels()[slice(3) if side == "right" else slice(3, 6)].copy()
        return s

    def check(self, model, args):
        im, a = args
        self.history = a[0, :, 33:].numpy().copy()
        if tuple(im.shape) != (1, 10, 48, 64) or tuple(a.shape) != (1, 9, 39):
            raise RuntimeError("input dimensions")
        if not np.array_equal(self.history[-1], self.channels().astype("f")):
            raise RuntimeError("touch mismatch")
        if self.mode == "vision" and self.history.any():
            raise RuntimeError("unmasked history")

    def residual(self):
        obs, imgs, z = self.camera.latest
        if self.cached != obs.ms:
            self.net.look(imgs, z)
            self.cached = obs.ms
        v = self.net(self.d.qpos[:33].copy(), self.channels())
        self.net.calls.clear()
        return v

    def validate_aux(self, a):
        # Same actuator limits, with incremental slew in control() for long goals.
        if set(a) - {"power", "head", "product", "opposition"}:
            raise ValueError("aux")
        cmd = frozen.live.decode(js(dict(a, frame=0, ms=200)), 0)
        out = {}
        for key, names in {
            "power": ["power"],
            "opposition": ["left_yaw", "right_yaw"],
            "head": ["head_0_act", "head_1_act"],
            "product": ["product_f1_flex", "product_f2_flex", "product_thumb_flex", "product_yaw"],
        }.items():
            if key in cmd:
                for name, value in zip(names, cmd[key], strict=True):
                    j = self.m.actuator(name).id
                    lo, hi = self.m.actuator_ctrlrange[j]
                    if self.m.actuator_ctrllimited[j] and not lo <= value <= hi:
                        raise ValueError(name)
                    out[j] = value
        return out

    def reachable(self, side, xyz, rot):
        # Same scratch inverse, measured robot joints and actuator bounds
        # as the per-tick check. Endpoint reachability is only a prerequisite.
        q, error = self.inverse(side, xyz, rot)
        ok = bool(np.isfinite(q).all() and np.isfinite(error) and error <= 0.00045)
        self.rec.note(
            self.steps, "ik", ok=ok, error_mm=float(error * 1000) if np.isfinite(error) else None
        )
        return ok

    def body_command(self,p,R,f=None,aux=None):
        if not hasattr(self,'body') or self.body.side!=self.active_side:
            self.body=BodyIK(self.m,getattr(self,'fixed_torso',False),self.active_side)
            if getattr(self,'mounting',False):
                self.body.stationary=True
                self.body.left_goal=self.read('left').xyz*.001
        self.body.balance=getattr(self,'balance',False) or getattr(self.body,'stationary',False)
        q,err=self.body.solve(self.d.qpos[:33].copy(),self.ctrl,p,R,self.edge.offset if self.edge else np.zeros(3),preview=f is None)
        ok=bool(err<=.00045)
        if f is None or not ok:
            self.rec.note(self.steps,'ik',ok=ok,error_mm=float(err*1000) if np.isfinite(err) else None)
        elif ok:
            self.origin=self.ctrl.copy()
            goal=self.origin.copy()
            for j,x in aux.items(): goal[j]=x
            diff=q-self.origin[self.body.act]
            goal[self.body.act]=self.origin[self.body.act]+diff*min(1.,.03/max(1e-8,max(abs(diff))))
            goal[self.flex[self.active_side]]=f
            self.delta=np.clip(goal-self.origin,-.03,.03)
            if getattr(self,'precision',False):
                yaw=self.m.actuator(self.active_side+'_yaw').id
                self.delta[yaw]=np.clip(self.delta[yaw],-.004,.004)
            turn=self.m.actuator('product_yaw').id
            if turn in aux:self.delta[turn]=np.clip(self.delta[turn],-.005,.005)
            self.idx=0
        return ok

    def control(self, side, p, R, f, aux, v, closing):
        measured = self.read(side)
        load = measured.load
        if not getattr(self, "transport", False):
            self.transfer_origin = None
        cmd = f.copy()
        if closing:
            prev = self.ctrl[self.flex[side]]
            residual = np.clip(v, -0.0025, 0.0025)
            balanced = getattr(self, "balanced", False) and side == "right"
            diff = np.mean(measured.flex[:2]) - measured.flex[2]
            target = np.array([1.5, 1.5, 3.0 + np.clip(12 * diff, -1.2, 0)]) if balanced else 3.0
            trim = np.clip(0.0015 * (target - load) + residual, -0.006, 0.003)
            cmd = np.where(
                load > 0.10,
                np.minimum(0.19, prev + trim),
                np.clip(f + residual, prev, prev + 0.006),
            )
            if balanced:
                # Two fingers oppose a single thumb. Bound the combined
                # elastic preload instead of saturating all three drives.
                paired = 0.028 - np.clip(0.20 * diff, -0.008, 0.012)
                cap = measured.flex + np.array([paired, paired, 0.056])
                cmd = np.minimum(cmd, np.maximum(prev - 0.006, cap))
            # Preserve the steady preload reference through transport.
            # Bounded corrections still use the same gated pad channels.
            if getattr(self, "transport", False):
                if getattr(self, "transfer_origin", None) is None:
                    self.transfer_origin = prev.copy()
                cmd = np.clip(cmd, self.transfer_origin - 0.008, self.transfer_origin + 0.008)
                if getattr(self,"edge",None):
                    preload=self.transfer_origin+np.array([.017,.017,.034])
                    # Unload a digit approaching the retention guard while
                    # keeping the opposite contacts preloaded.
                    goal=preload+np.clip(trim,-.003,.003)
                    if self.edge.flat is not None:
                        goal=np.minimum(self.grasp_ref+.088,goal)
                    cmd=np.clip(goal,prev-.002,prev+.002)
            if getattr(self,'yoke_hold',False):
                ref=self.yoke_origin
                target=ref+np.array([.006,.006,.012])+np.clip(.001*(np.array([1.5,1.5,3.])-load)+residual,-.004,.004)
                if self.open_lower:
                    target[0]-=self.open_lower
                    target[1]+=.024
                    target[2]+=.009
                cmd=np.clip(target,prev-.002,prev+.002)
            if getattr(self,'precision',False):
                # Resolve independent goals even when a different finger was
                # previously under load, with limited pressure relief.
                cmd=np.clip(f+np.clip(residual,-.0006,.0006)-np.minimum(.015,.003*np.maximum(load-1.3,0)),prev-.006,prev+.006)
            cmd = np.clip(cmd, -0.25, 0.32)
        self.finger_command=cmd.copy()
        ok = self.body_command(p,R,cmd,aux) if getattr(self,'coordinated',False) else super().control(side, p, R, cmd, aux)
        self.rec.note(
            self.steps,
            "net",
            image=self.cached,
            load=load,
            v=v,
            cmd=cmd,
            history_sha=hashlib.sha256(self.history.tobytes()).hexdigest(),
            ok=ok,
        )
        return ok


class Commands:
    def __init__(self, folder):
        self.cancel = folder / "CANCEL"
        self.signal = self.source = None
        self.buffer = b""
        try:
            self.fd = sys.stdin.fileno()
        except (AttributeError, OSError):
            self.fd = None

    def interrupt(self, n, frame):
        self.signal = signal.Signals(n).name

    def __call__(self):
        if self.signal:
            self.source = "signal"
            yield self.signal
        if self.cancel.exists():
            self.source = "cancel_file"
            yield "CANCEL"
        if self.fd is not None and select.select([self.fd], [], [], 0)[0]:
            self.source = "stdin"
            block = os.read(self.fd, 4096)
            self.buffer += block
            if not block:
                self.fd = None
                self.buffer += b"\n"
            *lines, self.buffer = self.buffer.split(b"\n")
            for line in lines:
                if line.strip():
                    yield line.strip().decode(errors="replace")[:256]
            if self.fd is None:
                yield "EOF"


def prepare(folder, mode, seed, limit_ms=None, wall_s=None):
    serial.ROOT = folder
    serial.check()
    with tempfile.TemporaryDirectory() as tmp:
        serial.ROOT = Path(tmp)
        serial.freeze()
        if digest(Path(tmp) / "freeze.json") != digest(C / "freeze.json"):
            raise RuntimeError("frozen files changed")
    serial.ROOT = folder
    return verify(mode, seed, limit_ms, wall_s)


def probe(mode, seed=0):
    # Actual frozen network, Home IK and aux decoding, synthetic RGB-D and raw pressure.
    class Sink:
        def note(self, *args, **data):
            self.data = data

    with tempfile.TemporaryDirectory() as tmp:
        proto = prepare(Path(tmp), mode, seed)
        a = Plant(load(), Sink(), mode, proto)
        imgs = np.zeros((3, 240, 320, 3), np.uint8)
        z = np.ones((240, 320), np.float32)
        from perception import Observation

        obs = Observation(0, {k: a.read(k) for k in a.ids}, {}, {"right": {}, "left": {}})
        a.camera.latest = (obs, imgs, z)
        results = []
        for raw in (0.0, 12.0, 27.0, 0.0):
            a.net.reset()
            a.cached = -1
            a.d.sensordata[:] = 0
            a.d.sensordata[0] = raw
            s = a.read("right")
            v = a.residual()
            aux = a.validate_aux({"power": [10], "product": [0, 0.18, 0, 0], "head": [-0.45, 0.9]})
            assert a.control("right", s.xyz, s.R, s.flex + 0.006, aux, v, True)
            results.append(dict(raw=raw, delta=a.delta[a.flex["right"]], **a.rec.data))
        diff = lambda key: not np.array_equal(results[0][key], results[1][key])
        assert diff("v") == diff("delta") == (mode == "fusion25")
        assert results[2]["load"][0] == (25 if mode == "fusion25" else 0)
        assert np.array_equal(results[0]["delta"], results[3]["delta"])
        g = Brain(seed).decide(obs, None).goal
        g.validate()
        a.validate_aux(g.aux)
        return {
            "mode": mode,
            "home": proto["home"],
            "model": proto["model"],
            "steps": a.steps,
            "probe": results,
        }


def episode(folder, mode, seed, limit_ms=None, wall_s=None, online=True):
    folder.mkdir(parents=True, exist_ok=False)
    commands = Commands(folder)
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, commands.interrupt)
    rec = Recorder(folder)
    a = None
    try:
        proto = prepare(folder, mode, seed, limit_ms, wall_s)
        proto["high_level"]="codex_exec" if online else "local"
        publish(folder / "freeze.json", proto)
        a = Plant(load(), rec, mode, proto)
        b = Brain(seed)
        b.program_pad=True
        b.lane='tilt'
        def install():
            from pad_fixture import record
            if (folder/'pad_install.npz').exists():raise RuntimeError('duplicate fixture')
            info=record(a.m,a.d,folder/'pad_install.npz')
            rec.note(a.steps,'program_install',fixture=info)
        rec.note(0, "start", mode=mode, seed=seed, setup_s=time.monotonic() - rec.epoch)
        a.camera.start()
        session = Session(a, rec, b, commands, limit_ms, wall_s)
        session.install_fixture=install
        if online:b.select=session.high_level
        return session.run()
    except BaseException as exc:
        rec.note(a.steps if a else 0, "invalid", reason=repr(exc))
        raise
    finally:
        if a and a.camera.ident is not None:
            a.camera.inbox.offer(None)
            a.camera.join()
            if a.fault:
                rec.note(a.steps, "invalid", reason=repr(a.fault))
            rec.note(
                a.steps,
                "closed",
                dropped=a.camera.inbox.dropped,
                camera_s=a.camera.seconds,
                frames=a.camera.frames,
            )
        rec.close()
        publish(
            folder / "seal.json",
            {
                n: digest_stream(folder / n)
                for n in ("freeze.json", "events.jsonl", "states.bin", "pad_install.npz")
                if (folder / n).exists()
            },
        )


def digest_stream(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["vision", "fusion25"], required=True)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--local-policy",action="store_true")
    p.add_argument("--probe", action="store_true")
    p.add_argument("--out", type=Path)
    p.add_argument("--limit-ms", type=int)
    p.add_argument("--wall-s", type=float)
    args = p.parse_args()
    if args.probe:
        print(js(probe(args.mode, args.seed)))
        return
    if not args.out:
        p.error("--out required for live runs")
    if any(n is not None and (not np.isfinite(n) or n <= 0) for n in (args.limit_ms, args.wall_s)):
        p.error("explicit limits must be finite and positive")
    print(
        episode(
            Path(os.environ["N1_CWD"]) / args.out, args.mode, args.seed, args.limit_ms, args.wall_s, not args.local_policy
        )
    )


if __name__ == "__main__":
    main()
