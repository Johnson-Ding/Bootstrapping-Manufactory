"""Local no-pin routing checks use simulated sensor packets and sealed controls."""
import unittest
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from brain import GRAPH,Brain
from fastener import row_center
from assembly33 import Fit
from goal_harness import Sample

class NoPin(unittest.TestCase):
    def test_no_pin_route(self):
        self.assertNotIn('pin',GRAPH)
        self.assertEqual(GRAPH['pad'],('link',))
        self.assertEqual(GRAPH['rest'],tuple('tight'+str(i) for i in range(6)))
        h=Sample(np.array([300.,450.,1000.]),np.eye(3),np.full(3,-.18),np.zeros(3))
        o=SimpleNamespace(ms=100,hands={'left':h,'right':h},points={},search=SimpleNamespace(motors=(),shoes=()))
        b=Brain(5)
        b.stage='link'
        b.phase='fit_link_view'
        b.fit=Fit()
        b.fit.mount=np.array([400.,400.,785.])
        plan=b.decide(o,'achieved')
        self.assertEqual(plan.phase,'fit_pad_look')
        self.assertEqual(b.stage,'pad')
        self.assertNotIn('pin',b.evidence)
        self.assertNotIn('pad',b.evidence)
        plan.goal.validate()
    def test_rack(self):
        q=np.array([[300+34*i,652.,790.5] for i in [0,1,3,4,5]]+[[515,628,789.]])
        np.testing.assert_allclose(row_center(q),[470.,652.,780.])
        self.assertIsNone(row_center(q[:2]))
    def test_sealed(self):
        root=Path(__file__).resolve().parent/'evidence'
        if not (root/'m09').is_dir():self.skipTest('local archive absent')
        d=np.load(next((root/'m09').glob('06f*.npz')))
        meta=json.loads(str(d['summary']))
        self.assertEqual(meta['action_start'],99193)
        self.assertEqual(d['rows'].shape[0],meta['end']-99193)
        moves=[g['phase'] for _,k,g in meta['actions'] if k=='decision']
        self.assertTrue(all('pin' not in x for x in moves))
        self.assertEqual(moves[0],'fit_pad_look')
        self.assertEqual(moves[-1],'fit_mount_inspect')

    def test_pair_changes_only_pin_expectations(self):
        root=Path(__file__).resolve().parent
        base=(root.parent/'n1_paircheck/test_pair.py').read_text()
        self.assertEqual((root/'pair_route.py').read_text(),base.replace(
            '"link", "pin", "pad", "bend"', '"link", "pad", "bend"'
        ).replace('("pin", "place"), ',''))

    def test_measurement_is_read_only(self):
        from score_no_pin import Measurements
        from nail_model import load,mj
        m=load()
        d=mj.MjData(m)
        prior=m.eq_data.copy(),d.eq_active.copy()
        events=[]
        ex=Measurements(m,events.append)
        ex.lock(d,'drive')
        self.assertEqual(events,[dict(joint='fasten_drive',time=0.,measured_only=True)])
        np.testing.assert_array_equal(m.eq_data,prior[0])
        np.testing.assert_array_equal(d.eq_active,prior[1])

    def test_audit_sealed_branch(self):
        from score_no_pin import digest
        root=Path(__file__).resolve().parent
        out=root/'evidence/u09'
        if not (out/'score.json').exists():self.skipTest('local sealed audit absent')
        report=json.loads((out/'score.json').read_text())
        self.assertEqual(report['sha'],digest(next(out.glob('06f*.npz'))))
        self.assertEqual(report['build'],digest(out/'src/SHA256SUMS'))
        for file in ['assembly33','brain','post','palm','fastener','driver','dual','runtime','whole']:
            self.assertEqual(digest(root.parent/'n1_no_pin'/'evidence'/'u09'/'src'/(file+'.py')),digest(out/'src'/(file+'.py')))
        self.assertEqual(report['ms'],211841)
        self.assertTrue(report['replayed_from_home'])
        official,alternate=(report[k]['checks'] for k in ['original','no_pin'])
        self.assertEqual(set(official)-{'pin'},set(alternate))
        self.assertFalse(official['link'])
        self.assertFalse(official['pin'])
        self.assertTrue(alternate['link'])
        self.assertTrue(alternate['screw_5'])
        self.assertFalse(report['no_pin']['passed'])
        self.assertEqual([k for k,v in alternate.items() if k.startswith('screw_') and v],['screw_5'])
        seat=json.loads((root/'evidence/seat.json').read_text())
        cut,mm,degrees=seat['cut_mm_deg']
        self.assertEqual(cut,99193)
        self.assertLessEqual(mm,.8)
        self.assertLessEqual(degrees,2.)
