import argparse
from pathlib import Path
import json
from .build import build, digest, ID
from .station import Station


def main():
    p = argparse.ArgumentParser()
    p.add_argument("action", choices=["build", "check", "sensors", "view"])
    p.add_argument("--out", type=Path)
    p.add_argument("--mode", choices=["vision", "fusion25"], default="vision")
    args = p.parse_args()
    if args.action == "build":
        if not args.out:
            p.error("use --out FILE.xml")
        xml = build()
        args.out.parent.mkdir(exist_ok=True, parents=True)
        with args.out.open("xb") as stream:
            stream.write(xml)
        print(ID, digest(xml))
        return
    if args.out:
        p.error("--out is for build only")
    station = Station()
    if args.action == "view":
        import mujoco.viewer

        with mujoco.viewer.launch_passive(station.model, station.data) as window:
            import time

            while window.is_running():
                window.sync()
                time.sleep(0.03)
        return
    info = station.check()
    if args.action == "sensors":
        frame = station.sense(args.mode)
        obs, images, depth = frame["observation"], frame["rgb"], frame["depth_m"]
        info.update(
            mode=args.mode,
            rgb=list(images.shape),
            depth=list(depth.shape),
            loads={s: h.load.tolist() for s, h in obs.hands.items()},
            unverified_candidates=len(obs.points),
            strips=len(obs.search.strips),
        )
    print(json.dumps(info))


if __name__ == "__main__":
    main()
