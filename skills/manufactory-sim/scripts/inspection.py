"""Re-score a fixed assembly inspection protocol from final-window maxima."""
import argparse
import hashlib
import json
import math
from pathlib import Path

CASE = Path(__file__).resolve().parents[1] / "examples/assembly02"
INPUT = CASE / "measurements.json"
DIGEST = "af36918cc71c735a280cf17ae2b510d3c737587264e7fe3a557202c3f9214698"
INTERFACES = {
    "adapter_board relative to mount_plate",
    "base_box relative to mount_plate",
    "spread_servo_case relative to base_box",
}
PARTS = {
    "mount_plate", "adapter_board", "base_box",
    "camera_mount_decoupler", "spread_servo_case", "idler_pin",
    "plate", "thumb_mount",
    *(f"{digit}_{part}" for digit in ("f1", "f2") for part in ("gear", "bearing", "turret")),
    *(f"{digit}_{part}" for digit in ("f1", "f2", "thumb")
      for part in ("servo_case", "finger_link", "fin")),
}


def fields(obj, keys):
    if not isinstance(obj, dict) or set(obj) != set(keys):
        raise ValueError(f"Expected fields {sorted(keys)}")


def unique(pairs):
    result = dict(pairs)
    if len(pairs) != len(result):
        raise ValueError("Duplicate field")
    return result


def failures(row, local):
    fields(row, ["max_mm", "max_deg", "receipt"] if local else ["max_mm", "max_deg"])
    reasons = []
    for key, limit in (("max_mm", 2), ("max_deg", 3)):
        value = row[key]
        if type(value) not in (float, int) or value < 0 or not math.isfinite(value):
            raise ValueError(f"Invalid {key}")
        if key == "max_deg" and value > 180:
            raise ValueError("Rotation error above 180 degrees")
        if value > limit:
            reasons.append(key)
    if local:
        if type(row["receipt"]) is not bool:
            raise ValueError("Expected a boolean receipt")
        if not row["receipt"]:
            reasons.append("receipt")
    return reasons


def evaluate(raw):
    data = json.loads(raw, object_pairs_hook=unique)
    protocol = dict(run="assembly02", revision="inspection-v1", window_s=2, reference="J7")
    fields(data, [*protocol, "interfaces", "parts"])
    if any(data[k] != v for k, v in protocol.items()):
        raise ValueError("Wrong run, revision, window or reference")
    fields(data["interfaces"], INTERFACES)
    fields(data["parts"], PARTS)
    local = {k: failures(v, True) for k, v in data["interfaces"].items()}
    whole = {k: failures(v, False) for k, v in data["parts"].items()}
    fitted = sum(not reasons for reasons in whole.values())
    return {
        **protocol,
        "input": "archived summary" if hashlib.sha256(raw).hexdigest() == DIGEST else "modified input",
        "receipts": sum(v["receipt"] for v in data["interfaces"].values()),
        "interface_failures": local,
        "interfaces_passed": sum(not reasons for reasons in local.values()),
        "neutral_fit_count": fitted,
        "required_relative_parts": len(whole),
        "neutral_fit_failures": {k: v for k, v in whole.items() if v},
        "geometry": "incomplete" if fitted < len(whole) else "geometry only",
        "functional_acceptance": "unverified",
    }


def verify():
    report = evaluate(INPUT.read_bytes())
    if report["input"] != "archived summary" or report != json.loads((CASE / "expected.json").read_bytes()):
        raise ValueError("Archived input or result mismatch")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path, help="Optional copy for sensitivity checks")
    args = parser.parse_args()
    try:
        result = evaluate(args.input.read_bytes()) if args.input else verify()
    except (ValueError, TypeError, OverflowError, OSError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))
