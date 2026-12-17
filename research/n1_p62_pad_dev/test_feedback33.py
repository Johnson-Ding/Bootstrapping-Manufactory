"""Sensor packet regression. No physics or policy invocation."""
from types import SimpleNamespace
import json
import unittest
import numpy as np
from feedback33 import History

class Feedback(unittest.TestCase):
    def test_samples_are_bounded_and_independent_of_sensor_updates(self):
        g=SimpleNamespace(side="left",xyz=[1.,2.,3.],rot=[0.,0.,0.],grip=[.1,.1,.1])
        for mode in ('vision','fusion25'):
            h=History(mode)
            s=SimpleNamespace(xyz=np.zeros(3),R=np.eye(3),flex=np.zeros(3),load=np.ones(3))
            h.start(100,'approach',g,s)
            for ms in range(200,1400,200):
                s.load+=.1
                h.control(ms-10,ms-200,s.xyz,s.R,s.flex,np.ones(3)*.001,s.flex+.002,1.,True)
                h.sample(ms,g,s)
            h.sample(1200,g,s,'achieved')
            prior=h.packet()
            s.load[:]=100.
            sample=prior['completed'][0]
            self.assertEqual([v['ms'] for v in sample['samples']],[600,800,1000,1200])
            self.assertEqual(sample['samples'][-1]['trim'],[.002]*3)
            if mode=='fusion25':self.assertEqual(sample['pad_delta_N'],[.6]*3)
            else:self.assertNotIn('pad_',json.dumps(prior))
            for i in range(3):
                h.start(1300+i,'check',g,s)
                h.sample(1300+i,g,s,'replan')
            self.assertEqual(len(prior['completed']),1)
            self.assertEqual(len(h.packet()['completed']),3)
