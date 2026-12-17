"""Read-only applicability report. Never changes the examiner revision or its marks."""
import json
import math
from pathlib import Path
import numpy as np
from nail_model import stamp,path
from brain import GRAPH
from offline import judge
from score_no_pin import digest


def applicability(m,program):
    scene = path('Maker')
    protocol = json.loads(Path('../../n1_fusion25/protocol.json').read_text())
    base = json.loads(Path('../../bh03i_vision_only/corrected/protocol.json').read_text())
    source = digest(scene)
    model = stamp(m)
    for frozen in (base,protocol):
        if (frozen['revision']!='N1-Maker' or frozen['model']!=model or
                frozen['files'].get(str(scene.resolve()))!=source):
            raise ValueError('unreviewed scene')
    gate = m.body('gate')
    joints = int(gate.jntnum[0])
    world = int(gate.weldid[0])==0
    if (joints or not world or any(m.joint(i).name=='hinge' for i in range(m.njnt))
            or not np.allclose(gate.quat, [math.sqrt(.5),0.,0.,-math.sqrt(.5)],atol=1e-10)
            or not np.allclose(gate.pos,[.71,.32,1.02])):
        raise ValueError('cannot establish fixed-open station')
    doors = {'opened','closed'}
    reference = '129df57c9b1e8ab8'
    required = set(judge.required_for(reference))
    actual = set(judge.required_for(protocol['revision']))
    if required & doors or actual!=required|doors or set(GRAPH)&doors:
        raise ValueError('unexpected requirement mapping')
    expected = (required-{'pin','pad'})|{'recorded','program_install','load_then_release'}
    expected.update('screw_'+str(i) for i in range(6))
    expected.update('stable_BH_'+part for part in ('thumb','f1','f2'))
    if set(program['checks'])!=expected|doors:
        raise ValueError('incomplete or unknown checks')
    checks = {k:program['checks'][k] for k in sorted(expected)}
    return dict(revision=protocol['revision'],scene_sha=source,model_sha=model,
                fixed_open_rules=reference,gate=dict(world_fixed=world,joints=joints,
                rotation_z_deg=-90.,quaternion=gate.quat.copy().tolist()),
                inapplicable=sorted(doors),checks=checks,
                all_applicable_passed=all(checks.values()))
