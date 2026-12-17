"""Synthetic policy boundary tests. Never load or write a trial."""
from types import SimpleNamespace
from dataclasses import replace
import unittest
import numpy as np
from brain import Brain,GRAPH,MOUNTS
from payload import present
from test_unified import SensorRig
from fork33 import Trace
from runtime import Request

class Proof(unittest.TestCase):
    def setUp(self):
        self.b=Brain()
        self.f=SimpleNamespace(flange=np.array([480.,35.,850.]),palm_yaw=0.)
        io=SensorRig(False)
        io.capture()
        self.o=replace(io.latest,ms=20,digest='original')
        self.o.points.update(weight=np.array([450.,30.,805.]),base=self.f.flange)
        for k,v in MOUNTS.items():self.o.points[k]=self.f.flange+v
        self.b.phase='fit_fast_payload_release'

    def test_independent_frame(self):
        b=self.b
        m=present(self.f,b,self.o,'achieved')
        self.assertGreaterEqual(m.dwell,300)
        for t,digest in [(20,'other'),(404,'original'),(404,'other')]:
            action=present(self.f,b,replace(self.o,ms=t,digest=digest),'achieved')
            self.assertEqual(action.kind,'blocked')
            self.assertIn('missing' if t==404 and digest=='other' else 'independent',action.reason)
        self.assertFalse(b.evidence)
        self.assertFalse(b.authorize(Request('submit','x',tuple(sorted(GRAPH))),404))

    def test_retained_until_cut(self):
        b=self.b
        t=Trace()
        b.evidence['scrape']={'ms':17,'observation':{'advance_mm':19}}
        t.note(20,'observe',image=20,observation=self.o.summary(),evidence=b.evidence)
        t.note(20,'task_observation',record=b.journal.capture(b,self.o,'achieved'))
        b.evidence.clear()
        t.note(33,'observe',image=33,observation=self.o.summary(),evidence=b.evidence)
        t.note(33,'request',kind='blocked')
        fresh=Brain()
        fresh.confirm=19
        fresh.journal.resume(fresh,t.events,15,20)
        self.assertIsNone(fresh.confirm)
        self.assertEqual(set(fresh.evidence),{'scrape'})
        self.assertEqual(fresh.journal.latest['release']['ms'],20)
        self.assertIsNone(fresh.journal.capture(fresh,self.o,'achieved'))
        self.assertEqual(t.events[-1][1],'request')
        fresh.journal.resume(fresh,t.events,20,33)
        self.assertFalse(fresh.evidence)

    def test_sensor_check_ignores_missing_or_stale_images(self):
        b=self.b
        b.phase='fit_fast_payload_scan'
        b.journal.capture(b,self.o,'achieved')
        self.assertEqual(set(b.evidence),set(MOUNTS))
        b.evidence.clear()
        b.journal.capture(b,self.o,'achieved')
        self.assertFalse(b.evidence)
        b.journal.capture(b,replace(self.o,ms=21,digest=''),'achieved')
        self.assertFalse(b.evidence)
        b.journal.capture(b,replace(self.o,ms=22,digest='unreached'),'timeout')
        self.assertFalse(b.evidence)

    def test_ordered_release(self):
        from function_audit import ordered
        a=np.zeros((6500,16))
        a[:,0]=np.arange(6500)
        a[:3000,15]=1
        a[:,7]=1
        a[3200:5300,14]=1
        self.assertNotIn('release',ordered(a))
        a[6170:,15]=1
        self.assertEqual(ordered(a)['release']['longest_ms'],330)
