"""Review a workcell brief before authoring. The host relays human decisions."""
import argparse
import hashlib
import json
from pathlib import Path

if __package__:
    from . import robot_fit
else:
    import robot_fit

FIELDS = ("goal", "evidence", "sku_changeover", "motion", "constraints",
          "options", "acceptance", "assumptions")


def review(brief, source):
    if not isinstance(brief, dict) or set(brief) != {*FIELDS, "questions", "profile"}:
        raise ValueError(f"Expected {FIELDS} with questions and profile")
    for field in FIELDS:
        if not isinstance(brief[field], str) or not brief[field].strip():
            raise ValueError(f"Missing {field}")
    questions = brief["questions"]
    if not isinstance(questions, list) or any(
        not isinstance(q, str) or not q.strip() for q in questions
    ):
        raise ValueError("questions must be a list of open decisions")
    fit = robot_fit.screen(brief["profile"])
    basis = {name: hashlib.sha256((source / name).read_bytes()).hexdigest()
             for name in ("brief.md", "sources.json", "sheet-01.jpg")
             if (source / name).is_file()}
    data = json.dumps([source.name, basis, brief, fit], sort_keys=True, ensure_ascii=False)
    return dict(brief=brief, fit=fit, revision=hashlib.sha256(data.encode()).hexdigest(),
                status="needs_answers" if questions or fit["questions"] else "awaiting_confirmation")


def confirm(record, revision, decision, reply):
    if record["status"] != "awaiting_confirmation":
        raise ValueError("Resolve open decisions and review the updated brief")
    if record["revision"] != revision:
        raise ValueError("Review the changed scene brief")
    if decision != "confirm" or not isinstance(reply, str) or not reply.strip():
        raise ValueError("Wait for explicit user confirmation")
    return dict(record, status="scope_confirmed", user_reply=reply.strip())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("brief", type=Path)
    parser.add_argument("--confirm", metavar="REVISION")
    parser.add_argument("--reply")
    args = parser.parse_args()
    result = review(json.loads(args.brief.read_text()), args.brief.resolve().parent)
    if args.confirm:
        result = confirm(result, args.confirm, "confirm", args.reply)
    print(json.dumps(result, indent=2, ensure_ascii=False))
