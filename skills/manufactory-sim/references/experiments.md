# Verification after environment review

Use event boundaries that an observer can verify. Separate what was observed in the reference, what was modeled and what a new experiment measured. A useful handoff includes the material constraints, planned actions, measurable thresholds, failure cases and recovery budget.

| Question | Evidence to retain |
| --- | --- |
| Did fingers grasp the object? | Per-finger contact and object lift after losing table support. Exclude contacts with nearby objects. |
| Did the fixture stay fixed? | Compare base and installed poses with initial poses in the world frame. Check relative motion if the reference camera moves. |
| Did insertion succeed? | Measure pose and stop contact before applying any fixture lock. Identify guide forces and collision exclusions. |
| Was a screw driven? | Measure tool engagement, angle and axial travel separately. A constraint does not demonstrate torque or preload. |
| Does the assembly work? | Test the product on a stated load after removing its support. Record hold time, drift, release and failure. |

## Scripted trial

The [workcell example](../examples/workcell/spec.json) contains a complete `trial` object. This is optional. Use a separate reviewed controller for perception or closed-loop policies.

- `duration_s` is a bounded positive duration up to 300 seconds. `commands` are strictly increasing `at_s` times starting at or after zero. `ctrl` maps actuator names to control targets. Unchanged targets persist. Values apply at the first tick at or after the requested time.
- Each check needs a unique `label`, a `metric` of `x`, `y`, `z` (body world position in m), `joint` (slide in m or hinge in radians) or `sensor` (scalar value), its named `target`, an inclusive `window_s` and one or more of `min`, `max`, `max_span`. Bounds are inclusive. Every sample in the window must pass. An empty check never passes.
- `runs/<time>/trace.csv` records time, total active contacts, measurements in check order, generalized positions and control values in model order. The terminal summary (also saved as `result.json` only with --report) includes the revision, engine, per-check extrema, sample counts and any failure. Exit codes are 0 for success, 1 for a failed trial, 2 for invalid input or a blocked operation.
- Describe an open-loop schedule as scripted. Sensor data logged for verification does not imply sensor feedback or reinforcement learning. Mark any ground-truth object poses accessed by a controller.

## Longer experiments

Record a chronological sequence of observations, command, goal predicate and outcome. If a grasp fails, retain the displaced part, open and back off, observe again, change the grasp or wrist pose and retry within a stated bound. Stop on repeated loss, unreachable geometry or unsafe contact. Do not reset objects to conceal misses. Log restored checkpoints separately from independent runs.

For manufacturing tasks split tool acquisition, printing, removal, assembly, fastening, wiring and functional testing where applicable. Mark unmodeled phases explicitly. If an environment change is needed, explain it and return to review. Keep training rollouts separate from held-out evaluations. If video is requested, synchronize views against the same timestamps. Label changes of speed, separate experiments and illustrative renders.

## Bootstrap Hand

Keep the two BH-03i exams separate. In **Cell**, three prefabricated modules mount on a free palm. Require all three in-place fastening receipts and, after withdrawal, maximum relative errors ≤2 mm and ≤3° for each module throughout the last two seconds. Report the four-axis exercise separately.

In **Maker**, two fingers are prefabricated. The remaining module is F2. Simulated contact starts after slicing, virtual cooling and support removal. Record these limits, along with simplified electrical connections and thread pitch.

1. Open the printer, use a held scraper to move the printed link at least 15 mm, remove it and close the door.
2. Assemble the drive, link, pin and tactile pad. Check bending, touch and module function. Install all three modules.
3. At each of six sites require the supporting hand and driven tool together for ≥1.5 s, rotation ≥7.9π rad and feed 1.95–2.06 mm. Recheck the final rotation. Keep individual measurements and receipts.
4. Withdraw both hands and check all three poses over the final 201 samples at 100 Hz against the Cell limits. Require the assembled hand to lift 30 g, hold for two seconds and actively release after loading.

Freeze the revision, model hash and controller. Keep each accepted decision paired with a recorded transition. Use only allowed sensors for control. Exclude truth-based demonstrations, attraction, corrective guides and hidden resets. Label preprogrammed, supervised and external frame-by-frame runs separately. Use sealed traces for independent scoring. All required checks must pass in the same run. Missing final audit means unscored. Never convert a step acknowledgement or an approved layout into a task pass.
