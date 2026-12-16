"""Check the protocol's negative controls and exercise both local RL environments."""
import importlib.util
import sys
import unittest
from pathlib import Path

import numpy as np

from research.hand import bh03_exam, bh03_open_exam


class ResearchTests(unittest.TestCase):
    def test_screw_requires_simultaneous_conditions(self):
        for examiner in (bh03_exam, bh03_open_exam):
            valid = [True, True, 1.0, True, 8.0, True, 9.0]
            self.assertTrue(examiner.eligible(*valid))
            for i in range(len(valid)):
                trial = valid.copy()
                trial[i] = 0
                self.assertFalse(examiner.eligible(*trial))
            self.assertFalse(examiner.qualified(8*np.pi, .002, 0, 3.0))
            self.assertTrue(examiner.qualified(8*np.pi, .002, 8*np.pi, 1.5))

    @unittest.skipUnless(importlib.util.find_spec("stable_baselines3"), "training extra")
    def test_generated_environments(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "research/building"))
        self.addCleanup(sys.path.pop, 0)
        from manufactory_sim.envs import FactoryAssemblyEnv, HomeBulbFixEnv
        for cls in (FactoryAssemblyEnv, HomeBulbFixEnv):
            env = cls()
            self.addCleanup(env.close)
            x, _ = env.reset(seed=77)
            np.testing.assert_array_equal(x, env.reset(seed=77)[0])
            y, reward, *_ = env.step(np.zeros(env.action_space.shape))
            self.assertTrue(env.observation_space.contains(y))
            self.assertTrue(np.isfinite(reward))

    @unittest.skipUnless(importlib.util.find_spec("torch"), "training extra")
    def test_system0_shape(self):
        import torch
        from research.stage2.net import S0
        with torch.inference_mode():
            out = S0().eval()(torch.zeros(1, 10, 48, 64), torch.zeros(1, 9, 39))
            self.assertEqual(tuple(out.shape), (1, 5))
            self.assertTrue(torch.isfinite(out).all())
