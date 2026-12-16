"""Regression checks for the lightweight review model and historical scorecards."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

import server

ROOT = Path(__file__).resolve().parents[1]


class BootstrapTest(unittest.TestCase):
    def test_rebuild_and_home(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            script = path / 'build.py'
            script.write_bytes((ROOT / 'robot/build.py').read_bytes())
            subprocess.run([sys.executable, script], check=True)
            scene = path / 'scene.xml'
            self.assertEqual(scene.read_bytes(), (ROOT / 'robot/scene.xml').read_bytes())
            model = mj.MjModel.from_xml_path(str(scene))
        self.assertEqual((model.nu, model.nsensor, model.neq), (14, 6, 0))
        for side in ('left', 'right'):
            self.assertEqual(model.camera(side).bodyid[0], model.body(side+'_palm').id)
            for suffix in ('f1_flex', 'f2_flex', 'thumb_yaw', 'thumb_flex'):
                name = side + '_' + suffix
                self.assertEqual(model.actuator(name).trnid[0], model.joint(name).id)
                self.assertEqual(model.joint(name).type[0], mj.mjtJoint.mjJNT_HINGE)
        data = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, data, model.key('home').id)
        mj.mj_step(model, data, nstep=350)
        np.testing.assert_allclose(data.qpos, model.key('home').qpos, atol=1e-7)
        self.assertEqual(data.ncon, 0)

    def test_world_views_follow_robot(self):
        import xml.etree.ElementTree as ET
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            (path / 'brief.md').write_text('Bench')
            robot = ET.parse(ROOT / 'robot/scene.xml')
            item = server.Fixture(label='Bench', frame=1, x=.8, y=0, length=.8,
                                  width=1.5, height=.7, evidence='estimate')
            with patch.object(server, 'ROBOT', path / 'robot.xml'):
                for names in [['layout','station','head','left','right'], ['layout','station','head']]:
                    robot.write(server.ROBOT)
                    server.build(path, [item], 'estimate')
                    spec = json.loads((path / 'spec.json').read_text())
                    self.assertEqual([v['camera'] for v in spec['views']], names)
                    self.assertTrue(spec['objects'][0]['fixed'])
                    mj.MjModel.from_xml_path(str(path / 'scene.xml'))
                    for body in robot.iter('body'):
                        for camera in body.findall('camera'):
                            if camera.get('name') != 'head':
                                body.remove(camera)

    def test_cell_assembly(self):
        cell, *maker = json.loads((ROOT / "examples/equipment/results.json").read_text())
        self.assertEqual(cell["run"], "Cell A")
        self.assertEqual(len(cell["modules"]), 3)
        for m in cell["modules"].values():
            self.assertTrue(m["receipt"] and m["max_mm"] <= 2 and m["max_deg"] <= 3)
        self.assertTrue(cell["passed"])
        self.assertEqual(len(maker), 4)
        self.assertTrue(all(not r["passed"] for r in maker))

    def test_sealed_maker_and_comparisons(self):
        data = json.loads((ROOT / 'examples/equipment/results.json').read_text())
        sealed = [r for r in data if r['station'] == 'Maker'
                  and r.get('checks', {}).get('recorded')]
        for r in sealed:
            checks = r['checks']
            self.assertEqual(r['passed'], all(checks.values()))
            self.assertEqual(r['screws'], [checks[f'screw_{i}'] for i in range(6)])
            self.assertEqual(r['fastening'], sum(r['screws']))
            self.assertEqual(set(r['modules']), {'BH_f1', 'BH_f2', 'BH_thumb'})
            for name, module in r['modules'].items():
                self.assertEqual(module['receipt'], checks[name])
                self.assertEqual(module['stable'], checks['stable_' + name])
        self.assertTrue({'Maker A', 'Maker B',
                         'Maker C', 'Maker D'}
                        <= {r['run'] for r in sealed})
