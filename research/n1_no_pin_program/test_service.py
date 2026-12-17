"""Zero-step test of the isolated installation record and its replay."""
import copy
import tempfile
import unittest
from pathlib import Path
import numpy as np
from nail_model import load,mj
from pad_service import install,active,state


class Service(unittest.TestCase):
    def test_fixed_open_applicability(self):
        from offline import judge
        from open_station import applicability
        required = set(judge.required_for('N1-Maker'))-{'pin','pad'}
        required.update(['recorded','load_then_release','program_install'])
        required.update('screw_'+str(i) for i in range(6))
        required.update('stable_BH_'+part for part in ('f1','f2','thumb'))
        data = dict(checks={k:k not in ('opened','closed') for k in required},passed=False)
        m=load()
        ref=copy.deepcopy(data)
        result=applicability(m,data)
        self.assertTrue(result['all_applicable_passed'])
        self.assertEqual(data,ref)
        data['checks']['screw_1']=False
        self.assertFalse(applicability(m,data)['all_applicable_passed'])
        del data['checks']['screw_2']
        with self.assertRaises(ValueError):
            applicability(m,data)

    def test_only_pad_changes_and_exact_replay(self):
        m=load()
        d=mj.MjData(m)
        mj.mj_resetDataKeyframe(m,d,m.key('home').id)
        mj.mj_forward(m,d)
        m2=copy.copy(m)
        d2=mj.MjData(m2)
        mj.mj_copyData(d2,m2,d)
        before=state(m,d)
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'test'
            event=install(m,d,path,0,'unit',True)
            self.assertEqual(event['relative_to'],'printed_link')
            self.assertEqual(event['constraint'],'fasten_pad')
            np.testing.assert_array_equal(d.eq_active,active(m))
            np.testing.assert_array_equal(state(m2,d2),before)
            saved=install(m2,d2,path,0,'unit')
            self.assertEqual(event,saved)
            np.testing.assert_array_equal(state(m,d),state(m2,d2))
            np.testing.assert_array_equal(m.eq_data,m2.eq_data)
            self.assertEqual(d.time,0.)
            with self.assertRaises(AssertionError):
                install(m,d,path,0,'unit')
