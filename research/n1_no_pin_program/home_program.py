"""Authorized Home entry. No checkpoint, prior record or score is accepted."""
import argparse
from dataclasses import asdict
from pathlib import Path
import signal
import time
import numpy as np
from core import Recorder, publish
from live import Commands, Plant, ROOT, digest_stream, load, prepare
from neutral import Center
from runtime import Session
from final_vision import current_view
from program_brain import ProgramBrain, FINAL
from provenance import Journal, fingerprint
from pad_service import active, install


class Continuous(Session):
    def __init__(self, folder, *args):
        super().__init__(*args)
        self.folder = folder
        self.trusted = self.brain.journal.tip
        self.centered = set()
        self.expected = self.io.m.eq_active0.copy()

    def boundary(self):
        o = super().boundary()
        if o is None or self.end:
            return
        b = self.brain
        if b.phase in FINAL:
            return current_view(o)
        if (b.phase=='fit_fast_view' and b.stage in ('seat0','seat1','seat2','seat3')
                and b.stage not in self.centered and max(o.hands['left'].load)<.1):
            self.centered.add(b.stage)
            c = Center(self.io.m)
            c.tray = b.stage in ('seat2','seat3')
            if (b.stage=='seat1' or c.tray and o.hands['left'].xyz[1]<520
                    or self.io.d.qpos[c.ids[10]]<-5.8):
                f = b.fit.post.palm.fast
                f.ready = False
                def waypoint():
                    self.io.body = c
                    return c.waypoint(self.io.d.qpos[:33].copy())
                f.center = waypoint
        return o

    def log(self,event,**data):
        if event=='observe':
            j = self.brain.journal
            r = j.rows[-1]
            if (r['prev']!=self.trusted.head or r['seq']!=self.trusted.count+1 or
                    r['ms']!=self.io.steps or r['packet']['sensor']!=fingerprint(data['observation'])):
                raise ValueError('live observation mismatch')
            data.update(provenance=r,tip=asdict(j.tip))
            self.trusted = j.tip
        super().log(event,**data)

    def plan(self):
        b = self.brain
        if b.journal.tip!=self.trusted:
            raise ValueError('untrusted controller history')
        phase = b.phase
        super().plan()
        if self.end or not self.move:
            return
        if (phase=='fit_stack_grasp_back' and self.move.phase=='fit_fast_escape'
                and self.last=='achieved'):
            t = self.io.steps
            install(self.io.m,self.io.d,self.folder/'program_pad',t,self.trusted.head,True)
            self.expected = active(self.io.m)
            self.log('program_install',parent=self.trusted.head,run=self.trusted.run)
            b.installed(self.trusted.run,t)
        if phase in ('fit_link_view','fit_stack_grasp_back','fit_tool_f2_stow_rest'):
            # A self-check on the current live history, with a separate session tip.
            # No disk history is ever ingested into a new Home episode.
            Journal.resume(b.journal.snapshot(), self.trusted,self.trusted.source,
                           self.io.steps,b.evidence)
            self.log('checkpoint',tip=asdict(self.trusted),phase=phase)

    def tick(self):
        super().tick()
        if not np.array_equal(self.io.d.eq_active,self.expected):
            raise ValueError('unexpected lock')


def episode(folder, seed):
    folder.mkdir(exist_ok=False)
    commands = Commands(folder)
    for sig in (signal.SIGTERM,signal.SIGINT):
        signal.signal(sig,commands.interrupt)
    rec = Recorder(folder)
    a = None
    try:
        proto = prepare(folder,'fusion25',seed)
        proto.update(version='3.3.3-no-pin-program-home',high_level='codex_exec')
        b = ProgramBrain(seed,fingerprint(proto))
        proto['provenance'] = b.journal.header
        publish(folder/'freeze.json',proto)
        a = Plant(load(),rec,'fusion25',proto)
        a.camera.inspect_mounts=True
        session = Continuous(folder,a,rec,b,commands)
        b.select = session.high_level
        rec.note(0,'start',seed=seed,mode=a.mode,setup_s=time.monotonic()-rec.epoch,
                 tip=asdict(session.trusted))
        a.camera.start()
        return session.run()
    except BaseException as exc:
        rec.note(a.steps if a else 0,'invalid',reason=repr(exc))
        raise
    finally:
        if a and a.camera.ident is not None:
            a.camera.inbox.offer(None)
            a.camera.join()
            if a.fault:
                rec.note(a.steps,'invalid',reason=repr(a.fault))
            rec.note(a.steps,'closed',dropped=a.camera.inbox.dropped,frames=a.camera.frames,
                     camera_s=a.camera.seconds)
        rec.close()
        publish(folder/'seal.json',{str(p.relative_to(folder)):digest_stream(p)
                                     for p in folder.rglob('*') if p.is_file() and p.name!='CANCEL'})


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--formal',action='store_true',required=True)
    parser.add_argument('label')
    args = parser.parse_args()
    if not args.label.isidentifier() or not __debug__:
        parser.error('invalid label or disabled assertions')
    ext = Path((ROOT/'EXTERNAL_ROOT').read_text().strip()).resolve(strict=True)
    if ext.parent!=Path('/mnt/manufactory') or not ext.name.startswith('n1_no_pin_program.'):
        parser.error('dedicated external directory required')
    run = ext/'evidence'/args.label
    if (ROOT/'evidence'/args.label).exists() or run.exists():
        parser.error('new label required')
    with (ROOT/'external.tsv').open('a') as index:
        index.write(f'evidence/{args.label}\t{run}\n')
    (ROOT/'evidence'/args.label).symlink_to(run)
    print(episode(run,5))
