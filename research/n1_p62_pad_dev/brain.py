"""Sensor-conditioned N1 skills. No file, model, receipt, or scorer access."""

import numpy as np
from goal_harness import Goal, logrot, norm

from edge import Edge,PHASES,approaches
from handle import BASIS, Search
from retention import Retention, opposition
from runtime import Move, Request
from transfer import CARRY, Transfer, paired
from viewpoints import REVIEW, VIEWS, VISIBLE, Views, recovery_views

SHOES = ("f1", "f2", "thumb")
MOUNTS = {"f1": [-28, 36, 0], "f2": [28, 36, 0], "thumb": [0, -36, 0]}
APPROACHES = ((-58, 0, 62), (-30, 35, 70), (-30, -35, 70), (0, 0, 85))
OPEN = -0.16
CLOSED = 0.135


def tasks():
    # Dependencies are assembly constraints. Choose among ready operations using
    # the current camera and wrist, retaining partial work across regrasp.
    graph = {
        "scrape": (),
        "remove": ("scrape",),
        "motor": ("remove",),
        "link": ("motor",),
        "pin": ("link",),
        "pad": ("pin",),
        "bend": ("pad",),
        "touch": ("bend",),
        "straighten": ("touch",),
    }
    for j, name in enumerate(SHOES):
        graph[name] = ("straighten",)
        for i in (2 * j, 2 * j + 1):
            graph[f"seat{i}"] = (name,)
            graph[f"tight{i}"] = (f"seat{i}",)
    graph["rest"] = tuple(f"tight{i}" for i in range(6))
    graph["present"] = ("rest",)
    graph["load"] = ("present",)
    graph["release"] = ("load",)
    return graph


GRAPH = tasks()


def item(stage):
    if stage.startswith("tight"):
        return "driver"
    if stage.startswith("seat"):
        return "screw"
    if stage in ("scrape", "remove"):
        return "scraper"
    if stage == "present":
        return "weight"
    if stage in ("bend", "touch", "straighten", "rest", "load", "release"):
        return ""
    return stage


def near(a, b, tol):
    return a is not None and b is not None and norm(a - b) <= tol


class Brain:
    def __init__(self, seed=0):
        self.search = Search()
        self.transfer = None
        self.edge = None
        self.select=None
        self.receiver=None
        self.fit=None
        self.released_at = None
        self.guard = None
        self.reviewing = None
        self.bias = np.random.default_rng(seed).uniform([-2, -0.6, -1], [2, 0.6, 1])
        from round_evidence import Journal
        self.journal=Journal()
        self.development_context={}
        self.evidence = {}
        self.stage = "scrape"
        self.phase = "home"
        self.views = Views()
        self.blocked = set()
        self.route = 0
        self.target = self.pick = self.anchor = self.before = None
        self.held = self.loaded = False
        self.last_move = None
        self.confirm = None
        self.reason = ""
        self.lookup = None
        self.seated = {}
        self.reference = {}
        self.last_ms = -1
        self.final_ok = False
        self.recovery = None

    def authorize(self, req, ms):
        if self.last_ms != ms:
            return False
        if req.kind == "blocked":
            return bool(self.reason and req.reason == self.reason and req.evidence)
        return (
            req.kind == "submit"
            and self.confirm is not None
            and ms > self.confirm
            and req.evidence == tuple(sorted(GRAPH))
            and set(self.evidence) == set(GRAPH)
            and self.phase == "verify_complete"
            and self.final_ok
        )

    def reconsider(self):
        self.confirm = None
        self.phase = "reobserve"

    def move(
        self,
        obs,
        phase,
        x=None,
        grip=None,
        side="right",
        speed=130,
        dwell=30,
        aux=None,
        watch=None,
        rot=None,
    ):
        s = obs.hands[side]
        x = s.xyz if x is None else np.asarray(x, dtype=float)
        grip = (CLOSED if self.held else OPEN) if grip is None else grip
        if rot is None:
            rot = (
                logrot(s.R)
                if norm(x - s.xyz) < 0.1
                else [0, -0.785 if item(self.stage) == "scraper" else 0, 0]
            )
            if item(self.stage) == "scraper" and phase in ("align", "approach", "retreat"):
                rot = logrot(self.search.axes.T)
        a = {"power": [0.0]}
        a.update(aux or {})
        timeout = min(
            30000,
            int(
                2300
                + 1000 * norm(x - s.xyz) / speed
                + dwell
                + 1000
                * max(
                    abs(a["power"][0]),
                    abs(self.last_move.goal.aux["power"][0]) if self.last_move else 0,
                )
                / 3
            ),
        )
        g = Goal(
            side,
            x.tolist(),
            list(rot),
            [grip] * 3,
            timeout,
            speed=speed,
            angular=0.40 if self.edge and phase in PHASES else 0.18 if self.guard and phase in ("unhook", "lift", *CARRY) else 1.1,
            tolerance=2.5,
            aux=a,
        )
        self.phase = phase
        if watch is None:
            watch = item(self.stage) if self.held else ""
        self.last_move = Move(phase, g, dwell, watch)
        self.start_ms = obs.ms
        return self.last_move

    def scan(self, obs, key):
        s = obs.hands["right"]
        if self.lookup != (self.stage, key):
            self.lookup = (self.stage, key)
            self.views = Views()
        if len(self.views.seen) == len(VIEWS):
            self.reason = f"{key} not localizable for {self.stage} across reachable views"
            return Request("blocked", self.reason, tuple(self.views.seen))
        find_tool = key == "scraper" and obs.search is not None and not self.held
        visible = find_tool and (
            len(obs.search.palms["right"].rays) >= 36 or bool(self.search.history)
        )
        guided = find_tool and self.search.hint is not None and obs.search.offset is not None
        options = (
            recovery_views(self.search.hint, obs.search)
            if guided
            else VISIBLE
            if visible
            else VIEWS
        )
        i, head = self.views.select(obs, options)
        if self.views.failed_wrist:
            alternate = self.views.alternate(s, self.held)
            if alternate is None:
                self.views.pending = None
                self.reason = f"{key}: no feasible scan wrist route at current observation"
                return Request("blocked", self.reason, tuple(self.views.failed_wrist))
            x, rot = alternate
            if (
                not self.held
                and (max(s.load) > 0.10 or max(abs(s.flex - OPEN)) > 0.018)
                and norm(x - s.xyz) > 1
            ):
                self.views.pending = None
                return self.move(obs, "free_wrist", x, rot=rot, speed=65, dwell=180)
            return self.move(obs, "scan", x, speed=65, aux={"head": list(head)}, dwell=180, rot=rot)
        # Clear the right wrist from the camera cone, retain a held part.
        x = s.xyz.copy()
        if not self.held:
            x += np.clip(np.array([515.0, -75.0, 1010.0]) - x, [-109, -85, -25], [75, 60, 30])
        rot = logrot(s.R) if self.held else [0, -0.38, 0]
        if visible and i > 0:
            x = s.xyz + np.clip(
                np.array([490.0, -120.0, 1000.0]) - s.xyz, [-80, -65, -30], [65, 85, 35]
            )
            rot = [0, (-0.785 if i % 2 else -0.48), 0]
        if guided:
            hint = self.search.hint
            aim = hint + [-22 if i % 2 == 0 else 22, 118 if i % 2 == 0 else 86, 110]
            aim[2] = np.clip(aim[2], 970, 1040)
            x = s.xyz + np.clip(aim - s.xyz, [-85, -75, -30], [75, 80, 50])
            rot = [0, -0.48 if i % 2 == 0 else -0.785, 0]
        return self.move(
            obs,
            "scan",
            x,
            aux={"head": list(head)},
            dwell=180,
            rot=rot,
        )

    def source(self, o):
        name = "weight" if self.stage == "load" else item(self.stage)
        if name == "scraper" and o.search is not None:
            # Only a current, cross-checked observation starts a pick. While
            # approaching, recheck the previous estimate against this palm view.
            if self.pick is not None:
                if self.phase in ("align", "approach"):
                    bright = o.search.bright
                    if (
                        self.phase == "approach"
                        and bright is not None
                        and near(o.hands["right"].xyz, self.target, 5)
                        and o.palms["right"].get("scraper", 0) >= 90
                        and bright.votes(self.pick, self.search.axes)
                        >= max(90, 0.55 * len(bright.rays))
                    ):
                        return self.pick
                    return (
                        self.pick
                        if o.search.side_at(self.pick)
                        or o.search.confirms(self.pick, self.search.axes)
                        else None
                    )
                if self.held and o.search.side_at(self.pick):
                    return self.pick
            if not self.held and self.phase not in ("close", "lift", "steady"):
                return self.search.add(o)
            return None
        if name != "screw":
            return o.points.get(name)
        screws = [
            v
            for k, v in o.points.items()
            if k.startswith("screw") and all(not near(v, t, 10) for t in self.seated.values())
        ]
        return min(screws, key=lambda p: norm(p - o.hands["right"].xyz), default=None)

    def attached(self, o, name):
        s = o.hands["right"]
        if self.loaded and not opposition(s):
            return False
        p = self.source(o)
        palm = o.palms["right"].get(name, 0)
        # A color patch on the table is not carried by the wrist.
        if self.anchor is not None and norm(s.xyz - self.anchor) > 22 and near(p, self.pick, 10):
            return False
        aligned = p is not None and near(p, s.xyz, 36)
        return bool(
            (palm >= (90 if name in ("scraper", "driver") else 6) or aligned)
            and (opposition(s) or np.mean(s.flex) > -0.08)
        )

    def monitor(self, o, a):
        if (
            a.phase == "scan"
            and item(self.stage) == "scraper"
            and not self.held
            and o.search is not None
        ):
            self.search.add(o)
        if self.guard and a.watch == "scraper":
            signal = self.guard.sample(o)
            if a.phase == "review":
                return None
            return signal
        if a.watch:
            if self.loaded and not opposition(o.hands["right"]):
                return "lost_pressure"
            if not self.attached(o, a.watch):
                return "lost_visual"
        if a.phase == "approach":
            p = self.source(o)
            if p is not None and 28 < norm(p - self.pick) < 95:
                return "target_moved"
        return None

    def recover(self, o, why):
        hint = self.guard.hint if self.guard else self.pick
        self.search = Search(hint if item(self.stage) == "scraper" else None)
        self.transfer = None
        self.guard = self.reviewing = None
        self.edge=None
        self.recovery = why
        self.held = self.loaded = False
        self.anchor = None
        self.route = (self.route + 1) % len(APPROACHES)
        self.views = Views()
        self.lookup = None
        self.pick = None
        # Power down before leaving the work. Reopen and resense after retreat.
        return self.move(o, "reopen", grip=OPEN, watch="", dwell=120)

    def failed(self, o, last):
        if last in ("lost_pressure", "lost_visual", "target_moved"):
            if self.stage == "load":
                self.evidence.pop("present", None)
            return self.recover(o, last)
        if self.phase == "scan":
            if last == "timeout":
                # An unfinished camera movement proves nothing about visibility.
                if self.held:
                    return self.use(o) if self.stage != "load" else self.test(o)
                self.phase = "reobserve"
                return self.plan(o)
            return self.scan(o, self.lookup[1])
        if self.phase in ("disengage", "clear_neck") and self.released_at is not None:
            return self.clear_neck(o, failed=True)
        if self.phase == "disengage":
            self.reason = "cannot clear handle before lateral motion"
            return Request("blocked", self.reason, (self.phase, last))
        if self.phase == "reopen" and item(self.stage) == "scraper" and o.search is not None:
            return self.withdraw(o)
        if self.phase in ("reopen", "retreat"):
            return self.scan(o, "recovery clearance")
        # Infeasibility is scoped to an unchanged scene and a distinct approach,
        # never a count of timeouts or drops.
        if last == "replan" and self.last_move is not None:
            aim = self.pick if self.phase == "align" else np.asarray(self.last_move.goal.xyz)
            key = (self.stage, self.phase, tuple(np.rint(aim / 5).astype(int)))
            self.blocked.add((key, self.route))
            if all((key, i) in self.blocked for i in range(len(APPROACHES))):
                self.reason = "same kinematic obstruction after all approach directions"
                return Request("blocked", self.reason, tuple(map(str, key)))
        if (
            self.held
            and self.attached(o, item(self.stage))
            and self.phase not in ("lift", "steady", "detour")
        ):
            self.route = (self.route + 1) % len(APPROACHES)
            return self.move(
                o,
                "detour",
                o.hands["right"].xyz + np.array(APPROACHES[self.route]) * 0.35,
                speed=60,
            )
        return self.recover(o, last)

    def withdraw(self, o):
        s = o.hands["right"]
        self.released_at = s.xyz.copy()
        self.release_area = o.palms["right"].get("scraper", 0)
        self.widened = False
        self.release_routes = iter(
            ([-62, 0, 0], [-70, 0, 22], [-32, 0, 75], [-95, 0, 65], [-110, 0, 92])
        )
        return self.clear_neck(o)

    def clear_neck(self, o, failed=False):
        # A finger housing can snag the shaft even with zero pad readings.
        # Move back along the shaft, never sideways, until a separate
        # observation verifies opening AND visual separation.
        s = o.hands["right"]
        area = o.palms["right"].get("scraper", 0)
        free = max(s.load) < 0.10 and max(abs(s.flex - (-0.24 if self.widened else OPEN))) < 0.018
        delta = s.xyz - self.released_at
        if (
            not failed
            and free
            and norm(delta) > 55
            and (area < 90 or area < 0.60 * self.release_area)
        ):
            self.released_at = None
            self.phase = "reobserve"
            return self.plan(o)
        if not failed and not self.widened and max(s.load) > 0.12 and not opposition(s):
            self.widened = True
            return self.move(
                o, "clear_neck", s.xyz, grip=-0.24, rot=logrot(s.R), speed=45, dwell=120
            )
        for d in self.release_routes:
            x = self.released_at + d
            if x[0] > s.xyz[0] + 2 or x[2] < s.xyz[2] - 2:
                continue
            phase = "disengage" if norm(delta) < 1 else "clear_neck"
            return self.move(
                o,
                phase,
                x,
                grip=-0.24 if self.widened else OPEN,
                rot=logrot(s.R),
                speed=45,
                dwell=120,
            )
        self.reason = "no feasible withdrawal with confirmed open fingers and handle clearance"
        return Request("blocked", self.reason, (tuple(delta), tuple(s.flex), area))

    def choose(self, o):
        ready = [
            k
            for k, deps in GRAPH.items()
            if k not in self.evidence and all(d in self.evidence for d in deps)
        ]
        if not ready:
            return None

        def rank(k):
            p = o.points.get(item(k))
            if k.startswith("seat"):
                p = next((v for n, v in o.points.items() if n.startswith("screw")), None)
            return (
                0 if k.startswith("tight") else 1 if k.startswith("seat") else 2,
                norm(o.hands["right"].xyz - p) if p is not None else float("inf"),
            )

        return min(ready, key=rank)

    def mark(self, o, detail, release=True):
        self.evidence[self.stage] = {"ms": o.ms, "observation": detail}
        self.blocked.clear()
        self.views = Views()
        self.lookup = None
        if self.held and release:
            self.held = self.loaded = False
            self.guard = self.reviewing = None
            return self.move(o, "put_down", grip=OPEN, dwell=120, watch="")
        self.phase = "select"
        return self.plan(o)

    def grasp(self, o):
        s = o.hands["right"]
        name = item(self.stage)
        p = self.source(o)
        if self.phase == "close":
            if (
                name == "scraper"
                and self.search.hint is not None
                and o.search is not None
                and not paired(s)
            ):
                return self.recover(o, "unopposed_regrasp")
            if name == "scraper":
                self.guard = Retention(o, self.pick, self.search.axes)
                self.anchor = s.xyz.copy()
                self.held = True
                self.loaded = opposition(s)
                if self.guard.sample(o):
                    return self.review(o)
                return self.move(o, "settle", dwell=280)
            self.loaded = opposition(s)
            if not self.attached(o, name):
                return self.recover(o, "empty")
            self.anchor = s.xyz.copy()
            self.held = True
            return self.move(o, "lift", s.xyz + [0, 0, 55], speed=65)
        if self.phase == "settle":
            if self.guard.stable_since is None or o.ms - self.guard.stable_since < 200:
                return self.review(o)
            return self.extract(o)
        if self.guard and self.phase in ("unhook", "lift") and s.xyz[2] - self.anchor[2] < 52:
            return self.extract(o)
        if self.phase == "lift":
            if self.guard and s.xyz[2] - self.anchor[2] < 35:
                return self.review(o)
            if s.xyz[2] - self.anchor[2] < 35:
                return self.recover(o, "no_lift")
            return self.move(o, "steady", dwell=500)
        if self.phase == "steady":
            if self.guard:
                if not self.guard.clear(o.ms):
                    return self.review(o)
                self.guard.verified = True
            if o.ms - self.start_ms < 500 or not self.attached(o, name):
                return self.recover(o, "slip")
            return self.use(o)
        occluded = p is None and (
            (name == "scraper" and o.search is not None) or o.palms["right"].get(name, 0) < 6
        )
        if self.phase == "approach":
            if not near(s.xyz, self.target, 5):
                return self.recover(o, "misaligned")
            if occluded:
                return self.recover(o, "occluded")
            return self.move(o, "close", grip=CLOSED, dwell=140)
        if self.phase == "align":
            if p is not None and near(p, self.pick, 20):
                self.target += 0.25 * (p - self.pick)
            if occluded:
                return self.scan(o, name)
            if name == "scraper":
                # Bring the opposed pad faces onto the grip sidewalls,
                # instead of pinching the lower two edges.
                self.target += 14.0 * self.search.axes[2]
            return self.move(o, "approach", self.target, speed=72)
        if p is None:
            return self.scan(o, name)
        self.loaded = False
        self.anchor = None
        self.pick = p.copy()
        offset = self.search.axes.T @ BASIS @ [8, 0, -8] if name == "scraper" else [0, 0, -3]
        self.target = p + offset + self.bias
        return self.move(o, "align", self.target + APPROACHES[self.route])

    def destination(self, o):
        p, k = o.points, self.stage
        if k in SHOES and "base" in p:
            return p["base"] + MOUNTS[k]
        if k in ("motor", "link", "pin", "pad") and "f2" in p:
            return (
                p["f2"]
                + {
                    "motor": [0, 0, 0],
                    "link": [0, 0, 43],
                    "pin": [0, 0, 43],
                    "pad": [0, -17.33, 99.45],
                }[k]
            )
        if k.startswith("seat"):
            i = int(k[-1])
            finger = SHOES[i // 2]
            if finger in p:
                return p[finger] + np.array([19.5, 14, 0]) * (1 if i % 2 else -1)
        if k.startswith("tight"):
            t = self.seated[int(k[-1])]
            return self.screw_at(o, t)
        if k == "present" and "base" in p:
            return p["base"] + [0, 0, 80]

    @staticmethod
    def screw_at(o, t):
        return min(
            (p for k, p in o.points.items() if k.startswith("screw") and near(p, t, 9)),
            key=lambda p: norm(p - t),
            default=None,
        )

    def edge_move(self,o,phase):
        e=self.edge
        while e.retry<4:
            pose=e.goal(o,phase)
            if pose is not None:
                x,r=pose
                return self.move(o,phase,x,rot=r,speed=155 if phase=='haul' else 95 if phase in ('draw','pull') else 150,aux={'head':[0,.87]})
            e.retry+=1
        return self.review(o,interrupted=True)

    def use(self, o):
        k = self.stage
        p = o.points
        if k in ("scrape", "remove"):
            if self.guard and o.search is not None and self.transfer:
                if self.phase=='over_fixture':
                    if self.transfer.next(o,self.phase) is None:
                        return self.review(o,interrupted=True)
                    self.edge=Edge(self.transfer,o)
                    if self.select:
                        options=approaches()
                        i=self.select(o,'tool grasp verified, before crossing frame',options)
                        self.edge.routes[:2]=[self.edge.routes[i],self.edge.routes[1-i]]
                    return self.edge_move(o,'open_lane')
                if self.edge and self.phase in PHASES[:3]:
                    if self.phase=='insert': self.before=self.edge.link.copy()
                    return self.edge_move(o,PHASES[PHASES.index(self.phase)+1])
                if self.edge and self.phase=='draw':return self.edge_move(o,'tilt')
                if self.edge and self.phase=='tilt':return self.edge_move(o,'press')
                if self.edge and self.phase=='press':return self.edge_move(o,'pull')
                if self.edge and self.phase=='reset_lip': return self.edge_move(o,'hook')
                if self.edge and self.phase=='hook': return self.edge_move(o,'extract_flat')
                if self.edge and self.phase in ('pull','select','haul','sill_draw','extract_flat','clear_bed'):
                    self.edge.update(o)
                    link=self.edge.tracked if o.ms-self.edge.tracked_at<420 else None
                    if link is not None and abs(link[1]-self.before[1])<135 and abs(link[2]-self.before[2])<95 and 15<=self.before[0]-link[0]<125:
                        if k=='scrape':return self.mark(o,{'advance_mm':self.before[0]-link[0],'link':link},release=False)
                        if link[0]<650:return self.mark(o,{'link':link})
                        self.before=link.copy()
                    if link is None or abs(link[1]-self.edge.link[1])>133 or abs(link[2]-self.edge.bed[2])>63 or abs(link[0]-self.before[0])>130:
                        return self.review(o,interrupted=True)
                    if self.phase=='select' and k=='remove':
                        self.edge.flat=link.copy()
                        return self.edge_move(o,'haul')
                    if self.edge.flat is not None and self.edge.flat[0]-link[0]<5:self.edge.stalls+=1
                    if self.edge.stalls>1:return self.review(o,interrupted=True)
                    self.edge.flat=link.copy()
                    if link[2]<self.edge.bed[2]-7:return self.edge_move(o,'clear_bed')
                    return self.edge_move(o,'reset_lip')
            if self.guard and o.search is not None and self.phase in ("steady", *CARRY[:-1]):
                if self.phase == "steady":
                    if "bed" not in p or "link" not in p or self.guard.rise is None:
                        return self.review(o, interrupted=True)
                    self.transfer = Transfer(o, self.guard)
                route = self.transfer.next(o, self.phase)
                if route is None:
                    return self.review(o, interrupted=True)
                phase, x, rot = route
                return self.move(
                    o,
                    phase,
                    x,
                    rot=rot,
                    speed=150,
                    aux={"head": [0, 0.87]} if phase == "cross_frame" else None,
                )
            link = p.get("link")
            if link is None:
                return self.scan(o, "link")
            if self.phase == "draw":
                delta = self.before[0] - link[0]
                if delta >= 15 and k == "scrape":
                    return self.mark(o, {"advance_mm": delta, "link": link}, release=False)
                if k == "remove" and link[0] < 650 and delta > 0:
                    return self.mark(o, {"link": link, "advance_mm": delta})
                if delta < 3:
                    return self.failed(o, "no_transfer")
            if self.phase == "insert":
                self.before = link.copy()
                return self.move(
                    o,
                    "draw",
                    o.hands["right"].xyz + [-85, 0, 4],
                    speed=48,
                    rot=self.transfer.insert_rot if self.transfer else None,
                )
            # Blade is forward and below the grip. Move below the link then draw outward.
            aim = link + [-260, 0, 35]
            if self.phase != "preinsert":
                return self.move(o, "preinsert", aim + [-60, 0, 30], aux={"head": [0, 0.87]})
            return self.move(
                o,
                "insert",
                aim,
                speed=52,
                rot=self.transfer.insert_rot
                if self.transfer and self.transfer.insert_rot is not None
                else None,
            )
        dest = self.destination(o)
        if dest is None:
            return self.scan(o, "destination")
        if k.startswith("tight"):
            return self.drive(o, dest)
        if self.phase == "place":
            if not near(dest, self.dest, 5):
                return self.failed(o, "fixture_moved")
            if k == "present":
                return (
                    self.mark(o, {"weight": p["weight"]}, release=False)
                    if near(p.get("weight"), dest, 18)
                    else self.failed(o, "weight")
                )
            self.held = self.loaded = False
            return self.move(o, "inspect_place", grip=OPEN, dwell=250)
        if self.phase == "over":
            self.dest = dest.copy()
            return self.move(o, "place", dest, speed=38, dwell=150)
        return self.move(o, "over", dest + [0, 0, 60])

    def drive(self, o, dest):
        s = o.hands["right"]
        finger = SHOES[int(self.stage[-1]) // 2]
        support = o.points.get(finger)
        if support is None:
            return self.scan(o, "support")
        if self.phase == "power_off":
            feed = self.before[2] - dest[2]
            if 1.5 <= feed <= 2.5 and near(self.before, dest, 3) and self.powered >= 3400:
                return self.mark(o, {"feed_mm": feed, "head": dest, "powered_ms": self.powered})
            return self.failed(o, "feed_unconfirmed")
        if self.phase == "drive":
            self.powered = o.ms - self.start_ms
            return self.move(o, "power_off", dwell=100)
        if self.phase == "engage":
            left = o.hands["left"]
            if not near(left.xyz, support, 26) or not (
                opposition(left) or o.palms["left"].get(finger, 0) >= 6
            ):
                return self.scan(o, "left support")
            self.before = dest.copy()
            return self.move(
                o, "drive", s.xyz + [0, 0, -2], speed=8, aux={"power": [8]}, dwell=3400
            )
        if self.phase == "brace":
            return self.move(o, "engage", dest + [0, 0, 137], speed=35, dwell=100)
        return self.move(
            o, "brace", support + [0, 0, 12], side="left", grip=0.08, speed=70, dwell=100
        )

    def test(self, o):
        k = self.stage
        p = o.points
        s = o.hands["right"]
        if k in ("bend", "straighten", "touch"):
            if "pad" not in p or "f2" not in p:
                return self.scan(o, "module")
            relative = p["pad"] - p["f2"]
            if k == "touch":
                if (
                    self.phase == "touch"
                    and near(s.xyz, p["pad"], 15)
                    and (opposition(s) or o.palms["right"].get("pad", 0) >= 6)
                ):
                    return self.mark(o, {"tcp": s.xyz, "pad": p["pad"]})
                if self.phase == "touch":
                    return self.scan(o, "touch alignment")
                return self.move(o, "touch", p["pad"], speed=30, dwell=150)
            if self.phase == k:
                delta = norm(relative - self.reference["pad"])
                if (k == "bend" and delta > 6) or (k == "straighten" and delta < 4):
                    return self.mark(o, {"motion_mm": delta})
                return self.failed(o, "no_flex")
            if k == "bend":
                self.reference["pad"] = relative.copy()
            return self.move(
                o,
                k,
                s.xyz + [0, 0, 45],
                aux={"product": [0, 0.2 if k == "bend" else 0, 0, 0]},
                dwell=400,
            )
        if k == "rest":
            if not self.assembled(o):
                return self.scan(o, "three mounted fingers")
            for side in ("left", "right"):
                h = o.hands[side]
                if norm(h.xyz - p["base"]) < 155 or max(h.flex) > 0:
                    return self.move(o, "withdraw", h.xyz + [0, 0, 100], side=side, grip=OPEN)
            if (
                self.phase == "rest"
                and o.ms - self.start_ms >= 2000
                and all(near(p[n], self.reference[n], 3) for n in SHOES)
            ):
                return self.mark(o, {"rest_ms": o.ms - self.start_ms})
            self.reference.update({n: p[n].copy() for n in SHOES})
            return self.move(o, "rest", dwell=2100)
        if "weight" not in p or "base" not in p:
            return self.scan(o, "weight")
        if k == "load":
            if self.phase == "clamp":
                self.held = self.loaded = False
                return self.move(o, "handover", grip=OPEN, dwell=150)
            if self.phase == "handover":
                self.before = p["weight"].copy()
                return self.move(o, "load", s.xyz + [0, 0, 110], grip=OPEN, dwell=2100)
            if self.phase == "load":
                if (
                    o.ms - self.start_ms >= 2000
                    and near(p["weight"], self.before, 4)
                    and p["weight"][2] > 823
                    and norm(s.xyz - p["weight"]) > 75
                ):
                    return self.mark(o, {"held_ms": o.ms - self.start_ms, "weight": p["weight"]})
                self.evidence.pop("present", None)
                return self.recover(o, "dropped_weight")
            return self.move(
                o, "clamp", watch="weight", aux={"product": [0.18, 0.18, 0.18, 0]}, dwell=350
            )
        if (
            self.phase == "release"
            and p["weight"][2] < 810
            and self.before[2] - p["weight"][2] > 15
        ):
            return self.mark(o, {"weight": p["weight"]})
        if self.phase == "release":
            return self.scan(o, "release confirmation")
        return self.move(o, "release", aux={"product": [-0.15, -0.15, -0.15, 0]}, dwell=500)

    def assembled(self, o):
        p = o.points
        return "base" in p and all(near(p.get(n), p["base"] + MOUNTS[n], 5) for n in SHOES)

    def plan(self, o):
        k = self.choose(o)
        if k is None:
            self.final_ok = (
                self.assembled(o) and "weight" in o.points and o.points["weight"][2] < 810
            )
            if not self.final_ok:
                self.confirm = None
                return self.scan(o, "final configuration")
            if self.confirm is not None and self.phase == "verify_complete" and o.ms > self.confirm:
                return Request(
                    "submit",
                    "all operations evidenced and release reobserved",
                    tuple(sorted(self.evidence)),
                )
            self.confirm = o.ms
            return self.move(o, "verify_complete", dwell=300)
        if self.stage != k:
            self.views = Views()
        self.stage = k
        if not item(k):
            return self.test(o)
        if self.held:
            return self.use(o)
        return self.grasp(o)

    def extract(self, o):
        phase, goal, rot, speed = self.guard.advance(o)
        return self.move(o, phase, goal, speed=speed, rot=logrot(rot), dwell=60)

    def receive(self,o,link):
        from receive import Receiver
        self.receiver=Receiver(o.ms,link)
        self.phase='receive_begin'
        return self.receiver.step(self,o,'achieved')

    def review(self, o, interrupted=False):
        if self.reviewing is None:
            self.reviewing = self.last_move
            self.looks = Views()
            self.interrupted = interrupted
        g = self.guard
        if self.phase == "review":
            if g.signal in ("lost_visual", "lost_pressure") and g.count >= 2:
                return self.recover(o, g.signal)
            if g.base is None and self.reviewing.phase == "close":
                g.base = g.edge(o)
            ready = self.reviewing.phase != "settle" or (
                g.stable_since is not None and o.ms - g.stable_since >= 200
            )
            if g.good >= 2 and not self.interrupted and ready and not (self.edge and self.reviewing.phase=='haul'):
                previous = self.reviewing
                self.reviewing = None
                if previous.phase == "close":
                    return self.move(o, "settle", dwell=280)
                if previous.phase != "steady" or g.clear(o.ms):
                    goal = previous.goal
                    return self.move(
                        o,
                        previous.phase,
                        goal.xyz,
                        speed=min(45, goal.speed),
                        rot=goal.rot,
                        aux=goal.aux,
                        dwell=previous.dwell,
                    )
                self.reviewing = previous
            # A pressure interruption at the step can settle again under
            # opposing load. Require fresh retention and a new workpiece fix.
            if self.edge and self.reviewing and self.reviewing.phase=='haul' and self.stage=='remove':
                self.edge.update(o)
                if self.edge.tracked_at==o.ms and self.edge.tracked[2]<self.edge.bed[2]-42:
                    return self.receive(o,self.edge.tracked)
                if g.good>=2 and ready and paired(o.hands['right']) and self.edge.tracked_at==o.ms and self.edge.tracked[2]<self.edge.bed[2]-5:
                    self.reviewing=None
                    return self.edge_move(o,'sill_draw')
            if (
                self.interrupted
                or (g.signal == "sliding" and g.count >= 2)
                or len(self.looks.seen) >= len(REVIEW)
            ):
                # Do not drag a potentially detached tool across the bench.
                # Lower locally, then release and reacquire from a fresh view.
                s = o.hands["right"]
                dz = np.clip(s.xyz[2] - self.anchor[2], 0, 65)
                self.recovery = g.signal or "clearance_unconfirmed"
                return self.move(
                    o,
                    "reseat",
                    s.xyz - [0, 0, dz] + g.forward * min(4.0, dz * 0.1),
                    speed=22,
                    rot=logrot(s.R),
                    watch="",
                    dwell=240,
                )
        _, head = self.looks.select(o, REVIEW)
        self.recovery = g.signal or "verify_clearance"
        return self.move(o, "review", aux={"head": list(head)}, dwell=460)

    def decide(self, o, last):
        self.last_ms = o.ms
        if self.receiver is not None:
            return self.receiver.step(self,o,last)
        if self.phase=="receive_let_go":
            from assembly33 import Fit
            self.fit=Fit()
        if self.fit is not None:return self.fit.step(self,o,last)
        if self.phase == "free_wrist":
            s = o.hands["right"]
            if last != "achieved" or max(s.load) > 0.10 or max(abs(s.flex - OPEN)) > 0.018:
                return self.withdraw(o)
            self.views.withdrawn = True
            return self.scan(o, self.lookup[1])
        if self.phase == "scan":
            if last == "replan" and self.last_move:
                g = self.last_move.goal
                self.views.failed_wrist.append(tuple([*g.xyz, *g.rot]))
            if last == "achieved" and self.views.failed_wrist:
                self.views.withdrawn = True
            self.views.finish(o, last)
        elif self.phase == "review":
            self.looks.finish(o, last)
        self.recovery = None
        if self.guard is not None:
            if self.phase == "reseat":
                if last != "achieved":
                    self.reason = "cannot lower tool for controlled release"
                    return Request("blocked", self.reason, (self.phase, last))
                return self.recover(o, "controlled_regrasp")
            if self.edge and self.phase in PHASES and last in ('timeout','replan'):
                if self.select and 0<self.edge.retry<3:
                    options=[dict(goal='use alternate yaw',yaw=self.edge.routes[self.edge.retry+1]),dict(goal='recheck attachment then regrasp')]
                    if self.select(o,last,options):return self.review(o,interrupted=True)
                self.edge.retry+=1
                return self.edge_move(o,self.phase)
            if self.transfer and last in ("timeout", "replan") and self.phase in CARRY:
                return self.review(o, interrupted=True)
            if self.last_move.watch == "scraper":
                symptom = self.guard.sample(o)
                if not self.guard.verified and last in ("timeout", "replan"):
                    return self.review(o, interrupted=True)
                if (
                    self.phase == "review"
                    or symptom
                    or last
                    in (
                        "pressure_gap",
                        "sliding",
                        "obscured",
                        "edge_hidden",
                        "lost_visual",
                        "lost_pressure",
                    )
                ):
                    return self.review(o)
        if last is not None and last != "achieved":
            return self.failed(o, last)
        if self.last_move and self.last_move.watch and not self.attached(o, self.last_move.watch):
            if self.stage == "load":
                self.evidence.pop("present", None)
            if self.guard is not None:
                return self.review(o)
            return self.recover(o, "detached")
        if self.phase in ("disengage", "clear_neck") and self.released_at is not None:
            return self.clear_neck(o)
        if self.phase == "reopen" and item(self.stage) == "scraper":
            if o.search is not None:
                return self.withdraw(o)
            s = o.hands["right"]
            return self.move(
                o, "disengage", s.xyz + [0, 0, 65], grip=OPEN, rot=logrot(s.R), speed=42
            )
        if self.phase in ("reopen", "disengage"):
            s = o.hands["right"]
            return self.move(o, "retreat", s.xyz + np.array(APPROACHES[self.route]) * 0.6)
        if self.phase == "inspect_place":
            dest = self.destination(o)
            pos = self.screw_at(o, self.dest) if self.stage.startswith("seat") else self.source(o)
            if near(dest, self.dest, 5) and near(pos, dest, 4):
                if self.stage.startswith("seat"):
                    self.seated[int(self.stage[-1])] = pos.copy()
                return self.mark(o, {"position": pos, "destination": dest})
            return self.recover(o, "placement_unconfirmed")
        if self.phase in ("align", "approach", "close", "settle", "unhook", "lift", "steady"):
            return self.grasp(o)
        if self.held and self.stage != "load":
            return self.use(o)
        return self.plan(o)
