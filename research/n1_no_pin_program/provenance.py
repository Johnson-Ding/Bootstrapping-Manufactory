"""Live sensor record. Restore only to the independently retained session tip."""
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import secrets


def pack(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False,
                      default=lambda x: x.tolist())


def fingerprint(value):
    return sha256(pack(value).encode()).hexdigest()


@dataclass(frozen=True)
class Tip:
    run: str
    source: str
    count: int
    ms: int
    head: str


class Journal:
    """The session retains the Tip separately. A file never defines its own trust root."""
    def __init__(self, source, run=None):
        self.header = dict(version=1, run=run or secrets.token_hex(24), source=source)
        self.tip = Tip(self.header['run'], source, 0, -1, fingerprint(self.header))
        self.rows = []
        self.ids = {}
        self.frames = set()

    def record(self, ms, frame, phase, outcome, packet, marks):
        t = self.tip
        if type(ms) is not int or ms < t.ms or (not t.count and (ms != 0 or phase != 'home')):
            raise ValueError('invalid observation clock or missing Home')
        if len(frame) != 64 or len(bytes.fromhex(frame)) != 32:
            raise ValueError('invalid image digest')
        if marks and (ms <= t.ms or frame in self.frames or outcome != 'achieved'):
            raise ValueError('marks require fresh achieved observation')
        if any(v['ms'] != ms or name in self.ids for name,v in marks.items()):
            raise ValueError('late or duplicate evidence')
        row = json.loads(pack(dict(run=t.run, seq=t.count+1, prev=t.head, ms=ms, frame=frame,
                                   phase=phase, outcome=outcome, packet=packet, marks=marks)))
        self.tip = Tip(t.run, t.source, t.count+1, ms, fingerprint(row))
        self.rows.append(row)
        self.frames.add(frame)
        self.ids.update({name:fingerprint(v) for name,v in marks.items()})
        return row

    def check(self, evidence):
        if {n:fingerprint(v) for n,v in evidence.items()} != self.ids:
            raise ValueError('evidence missing or changed')

    def snapshot(self):
        return pack(dict(header=self.header, rows=self.rows))

    @classmethod
    def resume(cls, saved, trusted, source, now, evidence):
        # Only a live session at this exact boundary can supply trusted, source and now.
        if source != trusted.source or now != trusted.ms:
            raise ValueError('wrong build or time')
        data = json.loads(saved)
        j = cls(source, trusted.run)
        if data['header'] != j.header or len(data['rows']) != trusted.count:
            raise ValueError('wrong episode or history length')
        for r in data['rows']:
            row = j.record(*(r[key] for key in ('ms','frame','phase','outcome','packet','marks')))
            if row != r:
                raise ValueError('chain discontinuity')
        if j.tip != trusted:
            raise ValueError('untrusted endpoint')
        j.check(evidence)
        return j
