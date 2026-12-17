"""Development only. A live 200 ms decision during a bounded hold, followed by an IK fault."""

import time
from pathlib import Path

from harness import Plant, Session, Tape, digest, encode, frozen
from servo import Abort


def run():
    folder = Path(".scratch") / ("exercise-" + str(time.time_ns()))
    folder.mkdir()
    print(folder)
    p = Plant("fusion25")
    t = Tape(folder, p)
    s = Session(p, t)
    try:
        t.note("start", mode=p.mode, freeze=frozen(), development=True, factor=3)
        s.capture()
        t.note("stimulus", reason="development_hold")
        s.apply(
            (
                0,
                dict(
                    decision="replace",
                    steps=[dict(op="wait", hand="left", target="self", args=[2000])],
                ),
                "dev",
            )
        )
        while p.ms < 1200 and (s.steps or s.servo.active):
            s.control()
        while s.bus.live:
            result = s.wait()
            if result:
                s.apply(result)
                break
        s.revoke()
        t.note("stimulus", reason="development_unreachable")
        s.apply(
            (
                -1,
                dict(
                    decision="replace",
                    steps=[
                        dict(
                            op="move",
                            hand="right",
                            target="self",
                            args=[820, 0, 0, 9, 9, 9],
                        )
                    ],
                ),
                "dev",
            )
        )
        try:
            s.control()
            raise AssertionError("expected IK rejection")
        except Abort as e:
            assert str(e) == "unreachable"
            s.fault(str(e), {})
        while not s.steps:
            result = s.wait()
            if result:
                s.apply(result)
        s.control()
        t.note(
            "end",
            reason="development_cut",
            actions=s.command_count,
            anomalies=s.anomalies,
            recoveries=s.world.recovered,
            blocked_s=t.blocked,
        )
    finally:
        s.bus.close(p.ms)
        p.renderer.close()
        t.rows.close()
        t.f.close()
    (folder / "seal.json").write_text(
        encode({x.name: digest(x) for x in folder.iterdir()})
    )


if __name__ == "__main__":
    run()
