import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
import os

import numpy as np
import mujoco as mj

from research.n1_public.build import build, ID
from research.n1_public.station import Station
from research.n1 import offline


class PublicCell(unittest.TestCase):
    def test_standalone(self):
        xml = build()
        self.assertEqual(xml, build())
        self.assertEqual(xml, Path("research/n1_public/station.xml").read_bytes())
        for forbidden in (b"file=", b"<include", b"<mesh", b"<texture", b"N1-Maker"):
            self.assertNotIn(forbidden, xml)
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "cell.xml"
            p.write_bytes(xml)
            m = mj.MjModel.from_xml_path(str(p))
            self.assertEqual(m.ncam, 3)
            self.assertEqual(m.nsensordata, 24)
            self.assertEqual(m.nu, 14)
            self.assertEqual(m.nmesh, 0)
            self.assertEqual(m.ntex, 0)
            self.assertEqual(mj.mj_id2name(m, mj.mjtObj.mjOBJ_CAMERA, 0), "head")
        with self.assertRaises(ValueError):
            offline.required_for(ID)

    def test_static(self):
        with patch.object(mj, "mj_step", side_effect=AssertionError("no physics")):
            s = Station()
            self.assertEqual(s.check()["revision"], ID)
            self.assertEqual(s.data.time, 0)
            self.assertTrue(np.isfinite(s.data.qacc).all())
            self.assertEqual(s.data.qpos.size, 63)
            for side in ("right", "left"):
                self.assertEqual(s.hands("vision")[side].R.shape, (3, 3))
            self.assertTrue(all(c.dist >= -1e-6 for c in s.data.contact))
            self.assertEqual(s.model.body("scraper").jntnum[0], 1)

    def test_modes(self):
        s = Station()
        s.data.sensordata[:] = np.arange(24)
        for hand in s.hands("vision").values():
            self.assertFalse(hand.load.any())
        hands = s.hands("fusion25")
        np.testing.assert_equal(hands["right"].load, [6, 8, 10])
        np.testing.assert_equal(hands["left"].load, [12, 14, 16])
        with self.assertRaises(ValueError):
            s.hands("unknown")

    @unittest.skipUnless(os.getenv("N1_RENDER") == "1", "requires offscreen GL")
    def test_perception(self):
        with patch.object(mj, "mj_step", side_effect=AssertionError("no physics")):
            s = Station()
            q = s.data.qpos.copy()
            for mode in ("vision", "fusion25"):
                frame = s.sense(mode)
                self.assertEqual(len(frame["joints"]), 14)
                self.assertEqual(frame["channels"].shape, (24,))
                self.assertEqual(frame["rgb"].shape, (3, 240, 320, 3))
                self.assertEqual(frame["depth_m"].shape, (240, 320))
                self.assertIsNotNone(frame["observation"].search)
                self.assertEqual(set(frame["calibration"]), {"head", "left", "right"})
                self.assertEqual(s.data.time, 0)
                np.testing.assert_array_equal(q, s.data.qpos)
                if mode == "vision":
                    self.assertFalse(frame["channels"].any())
