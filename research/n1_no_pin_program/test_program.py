"""Sensor and journal unit tests only. No physical run or archived evidence is issued."""
import json
from types import SimpleNamespace
import unittest
import numpy as np

from brain import GRAPH,MOUNTS
from final_vision import current_view,fit_shoes
from goal_harness import Sample
from perception import Observation
from program_brain import ProgramBrain
from provenance import Journal,fingerprint
from runtime import Session,Request


def frame(ms, head=None):
    base = np.array([500.,0.,875.])
    points = dict(palm_face=base,weight=np.array([350.,-202.,800.]))
    for k,d in MOUNTS.items():
        points['mount_'+k] = base+d
    hands = {k:Sample(np.array([220.,y,1110.]),np.eye(3),np.full(3,-.175),np.zeros(3))
             for k,y in [('left',360.),('right',-280.)]}
    return current_view(Observation(ms,hands,points,{'left':{},'right':{}},fingerprint(ms),
                    head_digest=fingerprint(ms if head is None else head)))


def fixture(omit=None):
    # Synthetic preceding observations isolate the final authorization path.
    b = ProgramBrain(5,'test')
    j = b.journal
    j.record(0,fingerprint(0),'home',None,{}, {})
    for i,k in enumerate(GRAPH,1):
        if k==omit or k=='release':
            continue
        detail = {'fixture':True}
        if k=='pad':
            b.pad_event = dict(kind='program_install',run=j.tip.run,installed_ms=i-1)
            detail.update(b.pad_event)
        b.evidence[k] = dict(ms=i,observation=detail)
        j.record(i,fingerprint(i),'unit_'+k,'achieved',{}, {k:b.evidence[k]})
    b.stage = 'load'
    b.move(frame(50),'fit_load_return_clear',grip=-.175,dwell=350)
    return b


class FinalGate(unittest.TestCase):
    def test_two_fresh_views_accepted(self):
        b = fixture()
        action = b.decide(frame(500),'achieved')
        self.assertEqual((action.phase,action.dwell),('verify_complete',300))
        action.goal.validate()
        req = b.decide(frame(800),'achieved')
        self.assertEqual(req.kind,'submit')
        self.assertTrue(b.authorize(req,800))
        self.assertFalse(b.authorize(req,801))
        result = []
        s = SimpleNamespace(brain=b,io=SimpleNamespace(steps=800),move=None,
                            log=lambda *a,**kw:None,stop=lambda reason,detail:result.append(reason))
        Session.request(s,req,'policy')
        self.assertEqual(result,['completion_claim'])

    def test_repeated_or_too_soon(self):
        for ms,head in [(500,500),(799,None),(850,500)]:
            b = fixture()
            b.decide(frame(500),'achieved')
            a = b.decide(frame(ms,head),'achieved')
            self.assertEqual(a.phase,'fit_final_view')
            self.assertIsNone(b.confirm)
            self.assertFalse(b.authorize(Request('submit','attempt',tuple(sorted(GRAPH))),ms))

    def test_occlusion_requires_new_pair(self):
        b = fixture()
        b.decide(frame(500),'achieved')
        o = frame(825)
        del o.points['f1']
        a = b.decide(o,'achieved')
        self.assertEqual(a.phase,'fit_final_view')
        self.assertIn('head',a.goal.aux)
        self.assertFalse(b.final_ok)
        self.assertEqual(b.decide(frame(1300),'achieved').phase,'verify_complete')
        self.assertTrue(b.authorize(b.decide(frame(1601),'achieved'),1601))

    def test_missing_or_modified_history(self):
        for k in ('remove','motor','tight5','touch','load'):
            b = fixture(k)
            a = b.decide(frame(500),'achieved')
            self.assertEqual(a.kind,'blocked')
            self.assertIn(k,a.reason)
        b = fixture()
        b.decide(frame(500),'achieved')
        req = b.decide(frame(810),'achieved')
        b.evidence['pad']['observation']['kind']='manual'
        self.assertFalse(b.authorize(req,810))

    def test_no_pin_or_manual_pad_path(self):
        from assembly33 import Fit
        b = ProgramBrain(5,'test')
        b.fit = Fit()
        b.fit.mount = np.array([400.,400.,785.])
        b.stage,b.phase = 'link','fit_link_view'
        o = frame(90)
        object.__setattr__(o,'search',SimpleNamespace(motors=(),shoes=()))
        a = b.fit.step(b,o,'achieved')
        self.assertEqual(a.phase,'fit_mount_clearance')
        b.phase = a.phase
        self.assertEqual(b.fit.step(b,o,'achieved').phase,'fit_mount_scan')
        self.assertEqual(set(b.evidence),{'link'})

    def test_physical_measurements_required(self):
        b = ProgramBrain(5,'test')
        o = frame(10)
        b.phase='fit_fast_escape'
        b.last_ms=10
        with self.assertRaises(ValueError):
            b.installed('other',10)
        b.move(o,'fit_fast_module_touch',grip=-.175,side='left',aux={'product':[0,0,0,0]})
        b.sample(frame(400),b.phase,'seat2')
        self.assertNotIn('touch',b.evidence)
        b.move(o,'fit_tool_pair_drive',grip=.21,dwell=2100,aux={'power':[10.]})
        b.drive_start = 10,1112.
        b.finish_drive(frame(3300),b.phase,'timeout')
        self.assertIsNone(b.drive_end)

    def test_timeout_needs_actual_feed_and_power_off(self):
        b = ProgramBrain(5,'test')
        b.evidence['seat4']={'ms':1}
        o = frame(50)
        b.move(o,'fit_tool_pair_drive',grip=.21,dwell=3000,aux={'power':[10.]})
        b.drive_start = 50,1112.
        done = frame(6300)
        done.hands['right'].load[2]=2.9
        done.hands['right'].flex[:]=[.19,.19,-.065]
        b.finish_drive(done,b.phase,'timeout')
        self.assertNotIn('tight4',b.evidence)
        b.move(done,'fit_tool_pair_off',grip=.21,dwell=85)
        after = frame(9800)
        after.hands['right'].load[2]=2.85
        after.hands['right'].flex[:]=[.19,.19,-.065]
        b.sample(after,b.phase,'tight4')
        mark=b.evidence['tight4']
        self.assertEqual(mark['ms'],9800)
        self.assertEqual(mark['observation']['result'],'timeout')
        self.assertAlmostEqual(mark['observation']['feed_mm'],2.)

    def test_live_module_probe_uses_encoder_deflection(self):
        b = ProgramBrain(5,'test')
        b.phase,b.last_ms='fit_fast_escape',10
        b.evidence={'link':{'ms':1},'f2':{'ms':9}}
        b.installed(b.journal.tip.run,10)
        with self.assertRaises(ValueError):
            b.installed(b.journal.tip.run,10)
        for i,(name,q,delta) in enumerate([('test',0.,0.),('touch',0.,.006),
                                           ('bend',.145,.004),('release',0.,.001)]):
            b.move(frame(11+400*i),'fit_fast_module_'+name,grip=-.16,side='left',
                   aux={'product':[0.,q,0.,0.]})
            o=frame(401+400*i)
            o.hands['left'].flex[:]=[-.16,-.16,-.16+delta]
            b.sample(o,b.phase,'seat2')
        self.assertTrue({'pad','touch','bend','straighten'}<=b.evidence.keys())
        self.assertEqual(b.evidence['pad']['observation']['kind'],'program_install')

    def test_unmodified_session_accepts_only_after_dwell(self):
        from home_program import Continuous
        events=[]
        rec=SimpleNamespace(note=lambda t,k,**data:events.append((t,k,data)))
        b=fixture()
        io=SimpleNamespace(steps=500,latest=frame(500),m=SimpleNamespace(eq_active0=np.array([])),capture=lambda:None,
                           validate_aux=lambda aux:{},read=lambda side:io.latest.hands[side])
        session=Continuous(None,io,rec,b)
        session.last='achieved'
        session.plan()
        self.assertEqual(session.move.phase,'verify_complete')
        self.assertIsNone(session.end)
        io.steps=825
        io.latest=frame(825)
        session.finish('achieved')
        session.plan()
        self.assertEqual(session.end,'completion_claim')
        views=[v for t,k,v in events if k=='observe']
        self.assertEqual(views[1]['provenance']['prev'],views[0]['tip']['head'])

    def test_f2_cannot_continue_without_probe(self):
        from mount2 import screw
        b = ProgramBrain(5,'test')
        b.stage,b.phase='seat2','fit_fast_module_swing'
        b.evidence['pad']={'ms':50}
        f=SimpleNamespace(base=np.array([500.,0.,875.]))
        a=screw(f,b,frame(100), 'achieved')
        self.assertEqual(a.phase,'fit_fast_module_clear')
        b.phase='fit_fast_module_swing'
        a=screw(f,b,frame(500), 'achieved')
        self.assertEqual(a.kind,'blocked')
        self.assertEqual(b.stage,'seat2')

    def test_shoe_depth_needs_measured_footprint(self):
        base = np.array([500.,0.,875.])
        xyz = np.array([[base+[x-28,y+36,5] for x in range(-23,24,3)] for y in range(-20,21,3)])
        mask = np.ones(xyz.shape[:2],bool)
        result = fit_shoes(base,xyz,mask)
        self.assertEqual(set(result),{'f1'})
        self.assertLess(np.linalg.norm(result['f1']-base-MOUNTS['f1']),2)
        mask[:8]=False
        self.assertFalse(fit_shoes(base,xyz,mask))


class Origin(unittest.TestCase):
    def test_only_pinned_live_boundary(self):
        b = fixture()
        j = b.journal
        def restore(snapshot, source='test', now=j.tip.ms):
            return Journal.resume(snapshot,j.tip,source,now,b.evidence)
        self.assertEqual(restore(j.snapshot()).tip,j.tip)
        with self.assertRaises(ValueError):
            restore(fixture().journal.snapshot())
        with self.assertRaises(ValueError):
            restore(j.snapshot(),source='other build')
        with self.assertRaises(ValueError):
            restore(j.snapshot(),now=j.tip.ms+1)
        for key,val in [('ms',0),('prev','fake'),('packet',{'extra':True}),('run','another')]:
            data = json.loads(j.snapshot())
            data['rows'][-1][key] = val
            with self.assertRaises(ValueError):
                restore(json.dumps(data))
        data = json.loads(j.snapshot())
        del data['rows'][9]
        with self.assertRaises(ValueError):
            restore(json.dumps(data))

    def test_no_backfill(self):
        j = Journal('test')
        with self.assertRaises(ValueError):
            j.record(10,fingerprint(10),'midrun','achieved',{}, {})
        j.record(0,fingerprint(0),'home',None,{}, {})
        with self.assertRaises(ValueError):
            j.record(100,fingerprint(100),'op','achieved',{}, {'motor':{'ms':99}})
        with self.assertRaises(ValueError):
            j.record(100,fingerprint(0),'op','achieved',{}, {'motor':{'ms':100}})


if __name__=='__main__':
    unittest.main()
