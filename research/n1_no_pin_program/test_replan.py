"""No-step negative controls for wrist rejections and interruption provenance."""

import os
import signal
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

from brain import Brain
from live import Commands
from runtime import Session
from test_unified import SensorRig, Sink
from transfer import Transfer, paired


class Recovery(unittest.TestCase):
    def test_cancel_sources(self):
        with tempfile.TemporaryDirectory() as td:
            for source in ("cancel_file", "signal", "stdin"):
                c = Commands(Path(td))
                fd, w = os.pipe()
                try:
                    c.fd = fd
                    c.cancel.unlink(missing_ok=True)
                    if source == "signal":
                        c.interrupt(signal.SIGTERM, None)
                    elif source == "cancel_file":
                        c.cancel.touch()
                    else:
                        os.write(w, b"CANCEL\n")
                    io, rec = SensorRig(False), Sink()
                    session = Session(io, rec, Brain(), c)
                    session.tick()
                    self.assertEqual(session.end, "user_stop")
                    self.assertEqual(
                        [e["source"] for e in rec.events if e["event"] == "cancel"], [source]
                    )
                    self.assertEqual(io.steps, 0)
                finally:
                    os.close(fd)
                    os.close(w)

    def test_scan_exhaustion_is_kinematic(self):
        for touch in (False, True):
            io, rec, b = SensorRig(touch), Sink(), Brain()
            session = Session(io, rec, b)
            with (
                patch.object(io, "control", return_value=False),
                patch.object(io, "advance", side_effect=AssertionError("no clock advance")),
            ):
                b.phase = "scan"
                b.lookup = ("scrape", "scraper")
                session.last = "replan"
                for _ in range(15):
                    session.tick()
                    if session.end:
                        break
            self.assertEqual(session.end, "cannot_continue")
            self.assertIn("no feasible scan wrist", rec.events[-1]["detail"])
            failed = [
                tuple(e["goal"]["xyz"] + e["goal"]["rot"])
                for e in rec.events
                if e["event"] == "decision"
            ]
            self.assertEqual(len(failed), len(set(failed)))
            self.assertGreater(len(failed), 1)
            self.assertEqual(b.views.seen, [])
            self.assertFalse(b.evidence)

    def test_repeated_goal_never_reaches_controller(self):
        io, rec, b = SensorRig(False), Sink(), Brain()
        session = Session(io, rec, b)
        session.tick()
        old = session.move
        with (
            patch.object(io, "control", return_value=False) as servo,
            patch.object(b, "decide", return_value=old),
        ):
            session.tick()
            session.tick()
            session.tick()
            self.assertEqual(servo.call_count, 1)
        self.assertEqual(session.end, "cannot_continue")
        self.assertEqual(io.steps, 0)
        self.assertFalse(b.evidence)

    def test_opposition_and_frame_clearance(self):
        io = SensorRig(False)
        io.capture()
        o = io.latest
        s = o.hands["right"]
        s.flex[:] = -0.05
        self.assertTrue(paired(s))
        s.load[:] = [2, 2, 0]
        self.assertFalse(paired(s))
        s.load[:] = [2, 2, 3]
        self.assertTrue(paired(s))
        s.load[:] = 0
        s.flex[2] = 0.12
        self.assertFalse(paired(s))
        s.flex[:] = -0.05
        o.points["bed"] = np.array([870, 140, 880])
        route = Transfer(o, SimpleNamespace(rise=38))
        self.assertIsNone(route.next(o, "clear_rest"))
        self.assertIsNone(route.next(o, "cross_frame"))
        self.assertIsNone(route.next(o, "raise_tool"))
        route.room = 3
        self.assertIsNone(route.next(o, "steady"))


if __name__ == "__main__":
    unittest.main()
