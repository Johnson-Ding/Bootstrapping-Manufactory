# Sealed simulation episodes

Use a fresh directory. Set SIM to the installed scripts/sim.py. This synthetic exercise requires no factory data, model login or graphics output.

```sh
python "$SIM" episode demo ./bench-runs --variants place drop push violation assembly_error
PIN=$(python -c 'import hashlib,pathlib;print(hashlib.sha256(pathlib.Path("bench-runs/0/seal.json").read_bytes()).hexdigest())')
python "$SIM" episode score ./bench-runs/0 --receipt "$PIN"
python "$SIM" episode replay ./bench-runs/0 --receipt "$PIN" --at 650
```

Expect one pass in five. The example derives the receipt locally for convenience. In production keep the receipt returned at close separately and compare against it. Hashes detect changed bytes but cannot authenticate the recorder. Never use data from the actor as independent evidence.

For MCP call episode_demo with the same variants. Use the returned batch, zero-based trial and receipt in episode_review. Omit at_ms to score, or specify an integer millisecond to inspect that slice. These tools accept synthetic fixtures and locally provisioned sealed runs only. No MCP tool grants human approval. For an approved MuJoCo axis use indexing_run and indexing_score. Environment reviews remain explicit and separate.

## Controller adapter

After human approval call episode.freeze(environment, exam, placement, vision_only=True, seed=0). Each dictionary must be nonempty. Include immutable scene, controller, camera calibration, starting state, placement and protocol digests as applicable. The exam may declare ordered, unique steps. Retain the resulting bytes. Run episode.execute(new_folder, frozen_bytes, port, policy). This is a trusted Python adapter boundary, not a process sandbox. The adapter owns the simulator and must bind the declared revisions to the actual loaded resources.

- System 2 receives a detached observation every 200 simulated milliseconds through a latest-only queue. Supply cached JSON-compatible rgb and optional depth via observe(). Additional joints and touch are available only when vision_only is false. Do not expose hidden poses or judgment to the actor. A slow consumer may skip observations.
- The policy returns None or a dictionary with target and a positive integer timeout_ms. valid(target) enforces adapter-specific limits. System 0 calls servo(target) every 10 ms and advance() every millisecond. A None target hands control to the local recovery or idle controller. The policy runs asynchronously.
- signal() returns lost once per slip. recover(reason) must use current observations to reopen, localize and regrasp in place or replan an expired action. Never reset on loss. There is no implicit episode deadline. Timeouts only retire the current action. An explicit termination() pair contains completed, user_abort, unable or infrastructure and a nonempty reason. Return None to continue. Scripted schedules still have their declared duration.
- The trusted recorder calls evidence() after each step. Return row as [object_xyz_mm, wrist_xyz_mm, lowest_height_mm, target_contact, opposed_contact, free, supported], violations as a list of observed rule IDs and an optional assembly milestone from independent instrumentation. Use booleans for contacts. The actor has no evidence or grading port. Store only freeze.json, events.jsonl and seal.json. No video, rendered replay or HTML report is created. Retain failures.
- Only after close call episode.score(folder, receipt). Each attempt tracks contact, 100 ms opposition, 15 mm lift with hand displacement and support checks, 500 ms hold, 30 mm transport and 300 ms settled release. A drop remains recorded across recovery. The ordered assembly audit returns the first unexpected or missing event. Physical thresholds for milestone detection belong to the trusted adapter. Violations are separate from achieved stages. The grader returns simulation time, successes, rounds, reason and evidence timestamps. Invalid seals are unscored.

The portable demo.py / grasp.py fixture adapts the v2 synthetic contract. Expected times are 1, 100, 151, 650, 650 and 1099 ms. The physical controller, private scenes, camera renderer and policy weights are outside this archive. No claim of full assembly or autonomous recovery follows from synthetic tests.
