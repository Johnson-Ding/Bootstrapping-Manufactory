"""CLI for layout, optional equipment, recipes, controlled execution and review."""

import argparse, secrets, json, hashlib
from pathlib import Path
import mujoco as mj
from intake import read_json, write_json, sha
from physics import reset, healthy, require
from line_model import EXAMPLES, compile_line
from judge import conditions, judge, report
import sim

BRIEF = (
    "Synthetic indexing cell. Confirm fixture placement, travel and encoder windows."
)


def preset(device, task):
    return dict(
        layout=read_json(EXAMPLES / "layout.json"),
        device=read_json(EXAMPLES / (device + ".json")),
        task=None if task == "none" else read_json(EXAMPLES / (task + ".json")),
    )


# Only these two synthetic recipes may run without an imported user decision.
FIXTURES = [
    "2966b0aeaa31373c27e0279446563a84e0381976bd01fede9b501c5b3a2eb862",
    "debfc835cdd40c3a66559eec34c56f50734b519f914a37a470339ea02cbf984d",
]


def fixture(case):
    spec = read_json(case / "spec.json")
    return (
        (case / "brief.md").read_text() == BRIEF
        and read_json(case / "sources.json") == []
        and hashlib.sha256(
            json.dumps(spec["line"], sort_keys=True).encode()
        ).hexdigest()
        in FIXTURES
    )


def build(case, recipe, *, fixture_only=False):
    xml, spec = compile_line(**recipe)
    if not case.exists():
        case.mkdir(parents=True)
        (case / "brief.md").write_text(
            BRIEF
            if recipe["layout"] == read_json(EXAMPLES / "layout.json")
            else recipe["layout"]["title"]
        )
        write_json(case / "sources.json", [])
    else:
        require(
            (case / "sources.json").is_file() and (case / "brief.md").is_file(),
            "Start a new case or use init",
        )
        if (case / "scene.xml").exists():
            require(
                "line" in read_json(case / "spec.json"),
                "Choose a dedicated indexing case",
            )
    (case / "scene.xml").write_text(xml)
    write_json(case / "spec.json", spec)
    require(sim.review(case, fixture_only=fixture_only) == 0, "Blocked review")
    return sim.revision(case)[0]


def execute(case, rev, synthetic=False):
    current, state = sim.status(case)
    require(current == rev, "Request does not match revision")
    review = case / "reviews" / rev
    recipe, m = conditions(review)
    if synthetic:
        require(
            state in ("pending", "fixture_only") and fixture(review),
            "Only a new synthetic fixture",
        )
        decision = dict(action="synthetic fixture", revision=rev)
    else:
        require(state == "approved", "Human approval required")
        decision = json.loads((case / "decisions.jsonl").read_text().splitlines()[-1])
        require(
            decision["revision"] == rev and decision["action"] == "approved",
            "Decision changed",
        )
    rid = secrets.token_hex(8)
    out = case / "runs" / rid
    out.mkdir(parents=True)
    write_json(
        out / "conditions.json",
        dict(recipe=recipe, run=rid, revision=rev, decision=decision),
    )
    d = reset(m)
    trace = []

    def observe(command):
        trace.append(
            dict(
                tick=len(trace),
                setpoint_mm=command,
                encoder_mm=float(d.sensor("encoder").data[0]) * 1000,
                audit_position_mm=float(d.qpos[0]) * 1000,
                audit_velocity_mm_s=float(d.qvel[0]) * 1000,
            )
        )

    observe(0)
    for op in recipe["task"]["steps"]:
        for _ in range(op["duration_ms"]):
            d.ctrl[m.actuator("drive").id] = op["command_mm"] / 1000
            mj.mj_step(m, d)
            mj.mj_forward(m, d)
            require(healthy(d), "Simulation unstable, unscored")
            observe(op["command_mm"])
    require(sim.status(case) == (rev, state), "Review changed during trial")
    write_json(out / "trace.json", trace)
    seal = {k: sha(out / k) for k in ("trace.json", "conditions.json")}
    seal.update(
        revision=rev, engine=mj.__version__, review_sha256=sha(review / "manifest.json")
    )
    write_json(out / "seal.json", seal)
    return rid


def main(args):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action", required=True)
    for key in ["build", "run", "score", "report", "demo"]:
        q = sub.add_parser(key)
        q.add_argument("case", type=Path)
        if key == "build":
            q.add_argument("--layout", type=Path, default=EXAMPLES / "layout.json")
            q.add_argument("--device", type=Path, default=EXAMPLES / "none.json")
            q.add_argument("--task", type=Path)
        if key == "demo":
            q.add_argument("--report", action="store_true")
        if key == "run":
            q.add_argument("revision")
        if key in ["score", "report"]:
            q.add_argument("run")
    a = p.parse_args(args)
    case = a.case.resolve()
    if a.action == "build":
        build(
            case,
            dict(
                layout=read_json(a.layout),
                device=read_json(a.device),
                task=read_json(a.task) if a.task else None,
            ),
        )
    elif a.action == "run":
        rid = execute(case, a.revision)
        print(json.dumps(judge(case, rid)[0]))
    elif a.action == "score":
        result, folder, *_ = judge(case, a.run)
        print(json.dumps(result, indent=2))
        return 0 if result["passed"] else 1
    elif a.action == "report":
        print(report(case, a.run))
    else:
        case.mkdir(parents=True, exist_ok=False)
        outcomes = []
        for key in ("pass", "miss"):
            f = case / key
            rev = build(f, preset("axis", key), fixture_only=not a.report)
            rid = execute(f, rev, synthetic=True)
            result, folder, *_ = judge(f, rid)
            if a.report:
                result["html"] = str(report(f, rid))
            outcomes.append(result)
            require(result["passed"] == (key == "pass"), "Reference result changed")
        print(
            json.dumps(
                dict(
                    rounds=len(outcomes),
                    successes=sum(r["passed"] for r in outcomes),
                    results=outcomes,
                )
            )
        )
    return 0
