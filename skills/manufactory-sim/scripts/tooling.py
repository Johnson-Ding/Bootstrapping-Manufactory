"""Tooling register: every fixture in a scene is traced to the customer's SOP or declared on its own."""

import argparse
import json
import sys
from pathlib import Path

from intake import read_json

ROLES = {
    "product": "the parts being made",
    "robot": "robot links and grippers",
    "building": "floor, bench and line transport",
    "sop": "named in the SOP and used as shown there",
    "sop_modified": "named in the SOP, geometry or use changed",
    "aid": "not in the SOP",
}
DECLARED = ("sop_modified", "aid")


def text(row, key):
    return isinstance(row.get(key), str) and row[key].strip()


def audit(register, bodies=(), forces=()):
    """bodies: names in the compiled scene. forces: names of forces or constraints the controller applies itself."""
    errors, seen = [], {}
    sop = {}
    for row in register.get("sop", []):
        if not (text(row, "name") and text(row, "source")):
            errors.append(f"SOP entry without name or source: {row}")
            continue
        if row["name"] in sop:
            errors.append(f"SOP entry listed twice: {row['name']}")
        sop[row["name"]] = row
    if not sop:
        errors.append("No SOP tooling list. Read it from the SOP first")
    for row in register.get("used", []):
        name, role = row.get("name"), row.get("role")
        if not text(row, "name") or role not in ROLES:
            errors.append(f"Entry without name or valid role: {row}")
            continue
        if role in ("sop", "sop_modified") and row.get("sop") not in sop:
            errors.append(f"{name}: claims SOP item {row.get('sop')!r}, which is not in the SOP list")
        if role == "sop_modified" and not text(row, "change"):
            errors.append(f"{name}: say what was changed against the SOP")
        if role == "aid":
            for key in ("why", "sop_way", "tried"):
                if not text(row, key):
                    errors.append(f"{name}: not in the SOP, so '{key}' is required")
        for key in row.get("bodies", []) + row.get("forces", []):
            if key in seen:
                errors.append(f"{key}: claimed by both {seen[key]} and {name}")
            seen[key] = name
    for key in sorted(set(bodies) | set(forces)):
        if key not in seen:
            errors.append(f"{key}: in the simulation but not in the register")
    used = {r.get("sop") for r in register.get("used", [])}
    replaced = {r.get("replaces") for r in register.get("used", []) if r.get("role") == "aid"}
    unused = [dict(name=n, source=r["source"], reason=r.get("not_used", "")) for n, r in sop.items() if n not in used]
    for r in unused:
        if not r["reason"].strip():
            errors.append(f"{r['name']}: in the SOP but unused, give 'not_used' a reason")
    return dict(
        ok=not errors,
        errors=errors,
        not_in_sop=[r for r in register.get("used", []) if r.get("role") == "aid"],
        changed=[r for r in register.get("used", []) if r.get("role") == "sop_modified"],
        sop_unused=unused,
        sop_replaced=sorted(x for x in replaced if x),
    )


def require(register, bodies=(), forces=()):
    """call before any run or report: refuses undeclared tooling"""
    result = audit(register, bodies, forces)
    if not result["ok"]:
        raise ValueError("Tooling not traceable to the SOP:\n  " + "\n  ".join(result["errors"]))
    return result


def scene_bodies(path):
    import mujoco as mj

    m = mj.MjModel.from_xml_path(str(path))
    return [m.body(i).name or f"body {i}" for i in range(1, m.nbody)]


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(prog="sim.py tooling", description=__doc__)
    ap.add_argument("register", type=Path)
    ap.add_argument("--scene", type=Path, help="MJCF whose bodies must all be registered")
    a = ap.parse_args(argv)
    result = audit(read_json(a.register), scene_bodies(a.scene) if a.scene else ())
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
