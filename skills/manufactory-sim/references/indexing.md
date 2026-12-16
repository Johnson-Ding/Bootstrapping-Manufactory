# Indexing station / 直线定位工位

Use a writable folder for case outputs. Set SKILL to the installed directory. Each build writes a review and prints the revision. A new recipe on the same layout creates another revision. Old runs remain associated with their own snapshots.

## Run the fixed example

```sh
SIM="$SKILL/scripts/sim.py"
CFG="$SKILL/examples/line"
python "$SIM" line demo ./inspection-demo
```

Read the terminal summary. Only add --report to line demo when rendered reports are requested. One script commands 155 then 430 mm. The other stops at 420 mm with the same 430 mm target. Both are synthetic test fixtures. The demo refuses an existing output directory and records no human approval.

## Build, attach and define

```sh
CASE=./indexing
python "$SIM" line build "$CASE" --layout "$CFG/layout.json"
python "$SIM" line build "$CASE" --layout "$CFG/layout.json" --device "$CFG/axis.json" --task "$CFG/pass.json"
python "$SIM" status "$CASE"
```

- Copy and edit [layout.json](../examples/line/layout.json). Set units to m, cm or mm. Box centers and full sizes are XYZ triples. The mount is the rail underside center. Use a gravity-aligned support. Cameras center on the mount. Record known dimensions, estimates, questions and references. For a site, first use [init](authoring.md) in a fresh case and replace the example layout. Inspect sampled frames, set refs to actual IDs such as S01-01 and cite at least one when media is supplied. No automatic calibration. Inspect mounting, footprint and clearance in review.html.
- Omit equipment for static inspection, or select [pallet](../examples/line/axis.json) or [gauge](../examples/line/gauge.json). Both implement a linear-x interface with a limited slide joint, position actuator and encoder. Set stroke in mm, carriage mass in kg and drive gains in SI units. This adapter has a fixed mount and rail length. Other kinematics need a compatible local MJCF and controller.
- Edit [pass.json](../examples/line/pass.json) independently. Each operation sets the carriage position from the slide origin, a separate target, inclusive tolerance in mm and a final hold interval. Integer durations must fit a 30 s maximum budget. The controller uses only scheduled commands. Home is the zero end. The joint encoder is ideal. The logged simulator position and velocity are audit-only.

## Run a reviewed user case

After the user approves the exact revision and requests execution, import the decision downloaded from review.html. Set REV to its revision. Do not mint approval on the user's behalf.

```sh
python "$SIM" decide "$CASE" --file "$DECISION"
python "$SIM" line run "$CASE" "$REV"
```

Set RUN to run_id in the returned JSON. Score again if needed. Only use the final report command on explicit request.

```sh
python "$SIM" line score "$CASE" "$RUN"
python "$SIM" line report "$CASE" "$RUN"
```

A score command returns 0 for pass, 1 for a measured failure and 2 for invalid evidence. Keep the entire case for rechecking. Each runs directory contains conditions, a 1 ms trajectory and a seal. The judge verifies the review, decision, hashes, engine and channels, repeats the frozen dynamics, and checks all samples in each closed final interval. A missing or changed record is unscored. Hashes detect changes against the retained records. They do not authenticate a human or guard against replacement of an entire archive. Reports show the two home views and measured encoder history, not a video. Hardware function and product quality are unverified.

## MCP

Use indexing_world with device none, axis or gauge, and task none, pass or miss. Supply layout and recipe objects for custom inputs. For a clip, inspect_video first and provide video_id plus the interpreted layout. Import the downloaded decision using the CLI in the returned world directory. Use indexing_run with world_id and revision, then indexing_score with world_id, run_id and optional report=true. No MCP approval command is provided. The original draft_world accepts trusted operator-configured MJCF with a named base and home pose. It defaults to fixtures only.
