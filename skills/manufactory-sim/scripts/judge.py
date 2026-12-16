"""Independent inspection of frozen inputs and recorded encoder observations."""

import math, re, json, html, base64
from pathlib import Path
import mujoco as mj
from intake import read_json, sha
from physics import require, reset, healthy, load_case
from line_model import compile_line, interface


def conditions(review):
    spec, _, m = load_case(review)
    recipe = spec["line"]
    xml, expected = compile_line(**recipe)
    require(
        expected == spec and xml == (review / "scene.xml").read_text(),
        "Rebuild changed recipe",
    )
    interface(m, recipe["device"])
    require(recipe["task"] is not None, "No scheduled task")
    return recipe, m


def judge(case, run_id):
    require(re.fullmatch("[a-f0-9]{16}", run_id), "Invalid trial ID")
    run = case / "runs" / run_id
    require(not run.is_symlink(), "Invalid run directory")
    record = read_json(run / "seal.json")
    rev = record["revision"]
    require(
        re.fullmatch("[a-f0-9]{16}", rev) and record["engine"] == mj.__version__,
        "Revision or engine mismatch",
    )
    review = case / "reviews" / rev
    manifest = read_json(review / "manifest.json")
    require(
        manifest["revision"] == rev
        and sha(review / "manifest.json") == record["review_sha256"],
        "Snapshot mismatch",
    )
    for key in [
        "scene.xml",
        "spec.json",
        "sources.json",
        "brief.md",
        "audit.json",
        *(
            []
            if "review.html" not in manifest["snapshot"]
            else ["view-02.png", "review.html"]
        ),
    ]:
        require(
            not (review / key).is_symlink()
            and sha(review / key) == manifest["snapshot"][key],
            "Missing or changed review file",
        )
    for key in ["scene.xml", "spec.json", "sources.json", "brief.md"]:
        require(manifest["inputs"][key] == manifest["snapshot"][key], "Input mismatch")
    require(not read_json(review / "audit.json")["errors"], "Blocked review")
    import sim

    require(
        sim.revision(review) == (rev, manifest["inputs"]), "Frozen revision mismatch"
    )
    for key, h in manifest["inputs"].items():
        require(
            not Path(key).is_absolute() and ".." not in Path(key).parts,
            "Invalid manifest entry",
        )
        if key.startswith("media/"):
            require(sha(review / key) == h, "Missing source")
    for key in ["trace.json", "conditions.json"]:
        require(
            not (run / key).is_symlink() and sha(run / key) == record[key],
            "Changed evidence",
        )
    frozen = read_json(run / "conditions.json")
    require(frozen["revision"] == rev and frozen["run"] == run_id, "Trial mismatch")
    decision = frozen["decision"]
    if "review.html" not in manifest["snapshot"]:
        require(decision["action"] == "synthetic fixture", "Missing human review")
    require(decision["revision"] == rev, "Wrong decision revision")
    if decision["action"] == "approved":
        require(
            decision
            in [
                json.loads(row)
                for row in (case / "decisions.jsonl").read_text().splitlines()
            ],
            "Decision missing",
        )
    else:
        from line import fixture

        require(
            decision["action"] == "synthetic fixture" and fixture(review),
            "Not the fixed test fixture",
        )
    recipe, m = conditions(review)
    require(frozen["recipe"] == recipe, "Conditions mismatch")
    trace = read_json(run / "trace.json")
    ops = recipe["task"]["steps"]
    require(
        len(trace) == 1 + sum(op["duration_ms"] for op in ops),
        "Evidence length mismatch",
    )
    d = reset(m)

    def verify(i, command):
        row = trace[i]
        require(
            set(row)
            == {
                "tick",
                "setpoint_mm",
                "encoder_mm",
                "audit_position_mm",
                "audit_velocity_mm_s",
            },
            "Missing channels",
        )
        require(
            all(type(v) in (float, int) and math.isfinite(v) for v in row.values()),
            "Bad sample",
        )
        require(
            row["tick"] == i and row["setpoint_mm"] == command,
            "Missing tick or wrong command",
        )
        for k, v in [
            ("encoder_mm", d.sensor("encoder").data[0]),
            ("audit_position_mm", d.qpos[0]),
            ("audit_velocity_mm_s", d.qvel[0]),
        ]:
            require(
                abs(row[k] - 1000 * v) < 1e-6, f"Physics replay disagrees at sample {i}"
            )

    verify(0, 0)
    results = []
    i = 0
    for op in ops:
        for _ in range(op["duration_ms"]):
            d.ctrl[0] = op["command_mm"] / 1000
            mj.mj_step(m, d)
            mj.mj_forward(m, d)
            require(healthy(d), "Unstable dynamics")
            i += 1
            verify(i, op["command_mm"])
        start = i - op["hold_ms"]
        peak = max(
            abs(row["encoder_mm"] - op["target_mm"]) for row in trace[start : i + 1]
        )
        passed = peak <= op["tolerance_mm"]
        results.append(
            dict(
                operation=op["operation"],
                window_ms=[start, i],
                peak_error_mm=peak,
                passed=passed,
                reason="" if passed else "outside tolerance during final hold",
            )
        )
    result = dict(
        revision=rev,
        run=run_id,
        engine=mj.__version__,
        samples=i + 1,
        mode="scripted simulation",
        review=decision["action"],
        checks=results,
        passed=all(a["passed"] for a in results),
        hardware="unverified",
        trace_sha256=record["trace.json"],
    )
    failed = next((a for a in results if not a["passed"]), None)
    result.update(
        run_id=run_id,
        elapsed_ms=i,
        rounds=1,
        successes=int(result["passed"]),
        stage=failed["operation"] if failed else "complete",
        reason=failed["reason"] if failed else "completed",
    )
    return result, run, review, recipe, trace


def report(case, run_id):
    result, run, review, recipe, trace = judge(case, run_id)
    from illustrate import render

    render(review)

    def image(p):
        return "data:image/png;base64," + base64.b64encode(p.read_bytes()).decode()

    esc = html.escape
    cards = "".join(
        f'<figure><img src="{image(p)}"><figcaption>{label}</figcaption></figure>'
        for label, p in [
            ("Blender Cycles", case / (review.name + "-blender-v1.png")),
            ("MuJoCo", review / "view-02.png"),
        ]
    )
    status = "PASS · 通过" if result["passed"] else "FAIL · 未通过"
    color = "#107451" if result["passed"] else "#bd401f"
    rows = "".join(
        f"<tr><td>{esc(r['operation'])}</td><td>{r['window_ms'][0]}–{r['window_ms'][1]} ms</td><td>{r['peak_error_mm']:.4f} mm</td><td>{'PASS' if r['passed'] else 'FAIL · ' + r['reason']}</td></tr>"
        for r in result["checks"]
    )

    def points(k):
        return " ".join(
            f"{i * 960 / (len(trace) - 1):.2f},{205 - a[k] * 0.38:.2f}"
            for i, a in enumerate(trace)
        )

    details = esc(
        json.dumps(
            dict(conditions=recipe, score=result, seal=read_json(run / "seal.json")),
            indent=2,
            ensure_ascii=False,
        )
    )
    page = f"""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
 <title>Manufactory · {status}</title><style>body{{font:16px/1.55 system-ui;color:#19252c;background:#f6f6f2;max-width:1080px;margin:auto;padding:4vw}}b{{color:{color}}}h1{{font-size:clamp(26px,4vw,48px);line-height:1.15;margin:14px 0}}section{{display:grid;grid-template-columns:1fr 1fr;gap:1rem}}figure{{margin:0}}img,svg,table{{width:100%;background:white}}td,th{{padding:10px;text-align:left}}pre{{white-space:pre-wrap;overflow-wrap:anywhere}}code{{overflow-wrap:anywhere}}summary{{cursor:pointer}}@media(max-width:650px){{h1{{text-wrap:balance}}section{{display:block}}td,th{{padding:4px;font-size:12px}}}}</style>
 <strong>MANUFACTORY SKILLS　/　SIMULATION</strong><h1>{esc(recipe["layout"]["title"])}</h1>
 <b>{status}</b>　{result["review"]} · <code>{review.name}</code>
 <p>Scripted positioning · 受控定位实验。仅核验编码器末段保持。未验证实机、工件质量或自主能力。</p>
 <section>{cards}</section><p>Home pose · 同一工位初态　/　MuJoCo {mj.__version__}　/　{len(trace)} samples</p>
 <h2>Travel · 位移</h2><svg viewBox="0 0 960 215"><polyline fill="none" stroke="#eb8915" stroke-width="5" points="{points("setpoint_mm")}"/><polyline fill="none" stroke="#08718a" stroke-width="3" points="{points("encoder_mm")}"/></svg>
 <p>🟧 Command　🟦 Encoder　·　0–500 mm　·　0–{len(trace) - 1} ms</p>
 <table><tr><th>Step</th><th>Hold</th><th>Peak error</th><th>Result</th></tr>{rows}</table>
 <p>Run <code>{run_id}</code> · Raw evidence in this run folder · trace.json / conditions.json / seal.json</p>
 <details><summary>Frozen inputs and recomputed score · 冻结输入与独立评分</summary><pre>{details}</pre></details></html>"""
    (run / "report.html").write_text(page, encoding="utf-8")
    return run / "report.html"
