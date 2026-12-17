"""Policy state only sees camera features and masked robot feedback."""

import numpy as np

from features import row_center
from goal_harness import logrot, norm
from handle import Search
from servo import Abort
from supervisor import OPS

MOUNTS = {"f1": [-28, 36, 0], "f2": [28, 36, 0], "thumb": [0, -36, 0]}
HOLES = {s + sign for s in MOUNTS for sign in "+-"}


def validate(a):
    if not isinstance(a, dict) or set(a) != {"op", "hand", "args", "target"}:
        raise Abort("schema")
    op, v = a["op"], a["args"]
    if (
        not isinstance(op, str)
        or op not in OPS
        or a["hand"] not in ("left", "right")
        or not isinstance(a["target"], str)
        or not isinstance(v, list)
        or len(v) != OPS[op]
        or any(
            type(x) not in (int, float)
            or not -1000 <= x <= 1000
            and not (op in ("drive", "wait") and x <= 5000 and x > 0)
            for x in v
        )
    ):
        raise Abort("invalid")
    if op in ("move", "carry", "insert", "blade", "probe"):
        if (
            norm(v[:3]) > (80 if op == "probe" else 125 if op == "insert" else 850)
            or len(v) > 3
            and v[3:] != [9, 9, 9]
            and norm(v[3:]) >= 3.14
        ):
            raise Abort("bounds")
    if op == "look" and (abs(v[0]) > 0.523 or not -0.35 <= v[1] <= 1.57):
        raise Abort("head")
    if op in ("grip", "support", "bend", "product", "load") and (
        min(v[:3]) < -0.25 or max(v[:3]) > 0.32
    ):
        raise Abort("flex")
    if op in ("oppose", "load", "product") and abs(v[-1]) > 0.75:
        raise Abort("yaw")
    if op == "drive" and (abs(v[0]) > 12 or a["target"] not in HOLES):
        raise Abort("driver")
    if op in ("drive", "wait") and not 10 <= v[-1] <= 5000:
        raise Abort("duration")


def rounded(x):
    return np.asarray(x).round(4).tolist()


class World:
    def __init__(self, mode):
        self.mode = mode
        self.search = Search()
        self.points = {}
        self.memory = {}
        self.history = []
        self.attempts = set()
        self.lost = {}
        self.recovered = 0

    def update(self, o):
        self.o = o
        v = o.search
        pts = {
            k: q
            for k, q in o.points.items()
            if not k.startswith("screw") and q.shape == (3,)
        }
        for name in ("f1", "thumb", "f2", "motor"):
            if name in pts and not (760 < pts[name][2] < 905 and pts[name][1] > 225):
                pts.pop(name)
        pts.pop("pin", None)
        pts.pop("driver", None)
        if "tool_cap" in pts:
            pts["driver"] = pts["tool_cap"]
        if len(v.rods) >= 2:
            cloud = v.rods
            if 8 < np.ptp(cloud[:, 0]) < 60 and np.ptp(cloud[:, 1]) < 9:
                pts["pin"] = 0.5 * (cloud.min(0) + cloud.max(0))
        if v.motors:
            pts["motor"] = v.motors[0]
        if v.shoes:
            pts["f2"] = v.shoes[0]
        if v.deck is not None:
            pts["palm"] = v.deck
            for k, mount in MOUNTS.items():
                pts[k + "_seat"] = v.deck + mount
                for sign, u in zip("+-", (1, -1)):
                    pts[k + sign] = v.deck + mount + np.array([19.5 * u, 14 * u, 0])
        q = o.points.get("rack_heads", [])
        rack = row_center(q)
        if rack is not None:
            for i in range(6):
                c = rack - [i * 34, 0, 0]
                if any(norm((x - c)[:2]) < 5 for x in q):
                    pts["rack" + str(i)] = c
        scraper = self.search.add(o)
        old = self.points.get("scraper")
        if scraper is not None:
            pts["scraper"] = scraper
        elif old is not None and (v.side_at(old) or v.confirms(old, self.search.axes)):
            pts["scraper"] = old
        self.points = pts
        self.memory.update({k: (o.ms, rounded(x)) for k, x in pts.items()})

    def failure(self, why, held):
        if why.startswith("lost_"):
            side = why.split("_")[-1]
            obj = held.get(side)
            self.lost[side] = [obj, False, False]
            if obj == "scraper":
                self.search = Search(self.o.hands[side].xyz)
            self.points.pop(obj, None)
        self.history.append(why)

    def check(self, a):
        op, s = a["op"], a["hand"]
        if s in self.lost and op not in ("look", "open", "wait", "oppose"):
            if not all(self.lost[s][1:]) or op not in ("move", "grip"):
                raise Abort("open_and_look_again")
            if op == "grip" and self.lost[s][0] != a["target"]:
                raise Abort("reacquire_original")
        if op == "install" and (
            "pin" not in self.attempts or "install" in self.attempts
        ):
            raise Abort("pad_boundary")
        if (
            op in ("bend", "product", "load", "release")
            and "install" not in self.attempts
        ):
            raise Abort("pad_required")

    def completed(self, a, held):
        op, s, k = a["op"], a["hand"], a["target"]
        self.history.append(a)
        if s in self.lost:
            if op == "open":
                self.lost[s][1] = True
            if op == "look" and self.lost[s][1]:
                self.lost[s][2] = True
            if op == "grip":
                self.lost.pop(s)
                self.recovered += 1
        if op == "insert":
            self.attempts.add(held.get(s, "insert"))
            if k in HOLES:
                self.attempts.add("seat_" + k)
        if op == "drive" and a["args"][0] > 0:
            self.attempts.add(k)
        if op in ("install", "blade", "rest", "release", "load", "probe"):
            self.attempts.add(op)
        if op == "bend":
            self.attempts.add(
                "bend"
                if a["args"][0] > 0.12
                else "return"
                if abs(a["args"][0]) < 0.03
                else "partial"
            )

    def ready(self):
        return not self.lost and self.attempts.issuperset(
            HOLES
            | {"seat_" + k for k in HOLES}
            | {
                "motor",
                "pin",
                "link",
                "blade",
                "install",
                "bend",
                "return",
                "probe",
                "rest",
                "load",
                "release",
            }
        )

    def packet(self, servo, steps):
        o = self.o
        return dict(
            ms=o.ms,
            image=o.digest,
            mode=self.mode,
            head=rounded(o.search.head),
            points={k: rounded(x) for k, x in self.points.items()},
            near_memory={
                k: x
                for k, x in self.memory.items()
                if k not in self.points and o.ms - x[0] < 5000
            },
            hands={
                k: dict(
                    xyz=rounded(h.xyz),
                    rotation=rounded(logrot(h.R)),
                    flex=rounded(h.flex),
                    pressure=rounded(h.load) if self.mode != "vision" else None,
                )
                for k, h in o.hands.items()
            },
            palm_pixels=o.palms,
            scraper_rot=rounded(logrot(self.search.axes.T)),
            scraper_strips=len(o.search.strips),
            active=servo.active,
            remaining=list(steps),
            held=dict(servo.held),
            short_trial_required=sorted(servo.trial),
            support=sorted(servo.support),
            reacquire={k: list(v) for k, v in self.lost.items()},
            attempts=sorted(self.attempts),
            recent=self.history[-9:],
        )
