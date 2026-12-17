"""Screen simulation candidates, never certify a real installation."""
from typing import Literal, TypedDict, get_args

Task = Literal["planar", "conveyor", "long_bed", "spatial", "pallet",
               "transport", "mobile_pick", "inspection", "unknown"]
Support = Literal["fixture", "independent", "simultaneous", "unknown"]
Change = Literal["stable", "recipe", "grip", "process", "unknown"]
Access = Literal["fixed", "floor", "stairs", "unknown"]
People = Literal["shared", "separated", "unknown"]


class Profile(TypedDict):
    task: Task
    support: Support
    change: Change
    access: Access
    people: People


ROUTES = {
    "planar": ("SCARA", "Cartesian stage", "Check vertical insertion, Z travel and yaw. A tilted approach can require six axes."),
    "conveyor": ("Delta with tracking", "SCARA with indexed feed", "Measure belt speed, pick window, loaded cycle and missed picks."),
    "long_bed": ("Cartesian gantry", "Rail-mounted arm", "Check overhead span, sag, services and the most distant corner."),
    "spatial": ("Fixed six-axis arm", "Reorient the fixture", "Check side access, wrist clearance and loaded retreat."),
    "pallet": ("Palletizing arm", "Six-axis arm", "Check the highest layer, far corner, load stability and required tilt."),
    "transport": ("AGV or AMR", "Conveyor or cart", "Compare fixed routes with changing traffic, docking and queue time."),
    "mobile_pick": ("Mobile manipulator", "AMR serving fixed arms", "Measure docking error, local re-registration and service contention."),
    "inspection": ("Wheeled inspection platform", "Fixed sensors", "Check blind spots, route coverage and revisits."),
    "unknown": (None, "Observe a full cycle", "Identify the action that limits the line."),
}


def screen(profile):
    if set(profile) != set(Profile.__annotations__):
        raise ValueError("Provide task, support, change, access and people")
    for field, kind in Profile.__annotations__.items():
        if profile[field] not in get_args(kind):
            raise ValueError(f"Invalid {field}")
    task = profile["task"]
    primary, alternative, check = ROUTES[task]
    checks = [check, "Verify tooling plus part mass, center of gravity, inertia, full path, process tolerance, takt and site exposure limits."]
    questions = []
    if task == "unknown":
        questions.append("Which step and orientation must be automated?")
    mobile = task in {"transport", "mobile_pick", "inspection"}
    if mobile and profile["access"] == "stairs":
        if task == "inspection":
            primary, alternative = "Legged inspection platform", "Fixed sensors at inaccessible points"
        else:
            primary, alternative = None, "Lift, transfer station or route redesign"
            questions.append("How will the load cross the level change?")
    elif mobile and profile["access"] != "floor":
        questions.append("Is there a traversable route between stations?")
        primary = None
    elif not mobile and profile["access"] in {"floor", "stairs"}:
        questions.append("Can the part come to one station or must the robot travel?")
        primary = None
    manipulates = task not in {"transport", "inspection", "unknown"}
    if manipulates:
        if profile["support"] == "simultaneous":
            checks.append("Prove overlapping independent contacts. Check coordination and mutual collisions.")
            if primary:
                alternative = primary + " with a support fixture or a separate holding station"
                primary = "Two coordinated arms or a dual-arm cell"
        elif profile["support"] == "unknown":
            questions.append("What holds the part during alignment and release?")
        if profile["change"] == "unknown":
            questions.append("What changes between the two most different SKUs?")
    if profile["access"] == "unknown" and not mobile:
        questions.append("Can all required poses be served from one base?")
    checks.append({
        "stable": "Benchmark dedicated tooling.",
        "recipe": "Try a common interface with parameter changes.",
        "grip": "Compare adaptive fingers, jaw exchange and tool exchange.",
        "process": "Compare reconfigurable fixtures, separate stations and manual exceptions.",
        "unknown": "Collect a changeover before assuming tool reuse.",
    }[profile["change"]])
    if profile["people"] == "unknown":
        questions.append("Who enters the work area during production, changeover and recovery?")
    if profile["people"] == "shared":
        checks.append("Compare safeguarded separation with a collaborative application at its assessed speed.")
    checks.append("Require application-specific safety assessment including tools, part and recovery before physical deployment.")
    return dict(scope="simulation shortlist only", candidate=primary, compare=alternative,
                checks=checks, questions=questions)


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("brief", type=Path)
    args = parser.parse_args()
    print(json.dumps(screen(json.loads(args.brief.read_text())["profile"]), indent=2))
