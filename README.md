# Real2Sim-Manufactory

From real-world settings to virtual worlds. From simulation to autonomous manufacturing.

[简体中文](README.zh-CN.md) · [Local homepage](homepage/index.html) · [Provenance · Apache-2.0](PROVENANCE.md)

[Website](https://johnson-ding.github.io/manufactory-site/) · [Source ZIP](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/archive/refs/heads/main.zip) · [Skills SHA-256](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/blob/main/downloads/SHA256SUMS) · [Training and reproduction](research/README.md)

**Start with a workcell video.** Scale the bench using measured dimensions. Test reach, grip and where the part lands after release. Without footage, try the sliding table and contact bench below.

[Download Skills ZIP](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/raw/main/downloads/manufactory-sim.zip) · [Bundled ZIP](downloads/manufactory-sim.zip) · [Copy for Claude Code](#download-and-install) · [Run manually](#quick-start) · [Explore 自举manufactory](examples/assembly02/README.md)

[Full-body Studio](https://johnson-ding.github.io/manufactory-site/studio/) · [Download Training Skill](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/raw/main/downloads/manufactory-training.zip) · [Transfer lab](https://johnson-ding.github.io/manufactory-site/studio/#lab)

The [Studio preview](studio/README.md) pairs a simplified [Rainbow Robotics RB-Y1A](studio/rby1/README.md) with a project-built BH-03i hand and printer bench. Drive, pose, switch grippers and replay motion. Kinematics only, without collision checks, dynamics or robot commands. The transfer lab runs separately.

![Two industrial arms face an open printer across a workbench](homepage/workcell.jpg)

*Illustrative workcell reconstruction rendered offline in Blender Cycles. The generic equipment and printed part were modeled separately from the runnable demo and the supervised case.*

**Local Studio**　From the full checkout with uv installed, run `uv run --frozen python skills/manufactory-sim/scripts/studio.py` to open the loopback UI, save experiments and rerun the MuJoCo checks. Or ask your agent to open local Studio with manufactory-sim. [Guide](studio/README.md)

## 01 · Deploy a factory environment

### Download and install

Save the [skill archive](downloads/manufactory-sim.zip) as manufactory-sim.zip in a new, empty project. The full source package also contains it under downloads. The archive includes scripts, exercises and offline inspection data. The MCP server requires the full project.

Open Claude Code in that project and paste the following into the **chat input**. Copying only transfers text. Send it and review tool requests. Installation is project-local.

```text
Inspect manufactory-sim.zip in this folder and install it only under this project’s .claude/skills. Stop if the skill exists. Explain dependencies and wait for approval, then use uv and Python 3.12 to run the skill’s synthetic line demo and show the PASS and FAIL results and explain each verdict.
```

The project entry is `.claude/skills/manufactory-sim/SKILL.md`. Try `/manufactory-sim` in a new project session after installation. Offline testing confirmed Claude Code discovered the skill. Installation by a live model is unverified. Share only permitted material.

### Quick start

Use uv, Python 3.12, unzip, and optionally OpenGL and Blender 5 for rendered reports. The first run downloads dependencies. No assistant, video or robot is needed. In a new folder containing only the ZIP, run this in a POSIX shell. If already installed, set the first variable and use only the last command. Choose a fresh output folder for each repeat.

```sh
SKILL=.claude/skills/manufactory-sim
test ! -e "$SKILL" &&
  mkdir -p .claude/skills &&
  unzip -n manufactory-sim.zip -d .claude/skills &&
  uv run --no-project --python 3.12 --with-requirements "$SKILL/scripts/requirements.txt" python "$SKILL/scripts/sim.py" line demo first-station
```

Read the terminal summary. Append `--report` only to request rendered reports. The second move targets 430 mm within ±1 mm over the final 200 ms. Commands of 430 and 420 mm should produce PASS and FAIL respectively. Seeing both means the tutorial ran as expected. A scripted simulation with an ideal encoder cannot establish autonomous performance or hardware acceptance. Use a fresh folder to repeat.

[Configure the layout, device and task separately](skills/manufactory-sim/references/indexing.md). Review user cases with a person and run only an approved, requested revision.

### Build a workcell with the full project

Follow the [authoring and review guide](skills/manufactory-sim/references/authoring.md) to interpret footage and use known dimensions to scale an editable MuJoCo workcell. Record measurements, estimates and open questions separately. Start with fixed fixtures and add compatible robots or tools. Freeze the operations, object, targets, tolerances, hold times and budget for human review. Sampling video cannot recover hidden geometry automatically.

### Fixtures and optional arms

Use a local checkout, Python 3.12 and uv. Rendering needs a working MuJoCo OpenGL backend. Add Blender 5 on PATH for both views and FFmpeg with ffprobe for video and the smoke test. The first sync downloads packages. Run commands from the project root.

```sh
uv sync --locked --python 3.12
uv run --frozen python demo.py --native
uv run --frozen python demo.py
uv run --frozen python demo.py --equipment
```

Each command creates a new workcell. Open the printed technical review for dimensions, camera views, drift and contact checks. Open the last path for the preview. Without `--native` it switches between a Blender still and MuJoCo at the same pose. The first two examples contain fixtures only. The last adds a simplified BH-03i platform with palm cameras. All workpieces here are fixed. The 0.35 s initial audit cannot establish reachability, detect every fixed-to-fixed overlap or certify a process.

[Open the standalone N1-Public-01 workcell](research/n1_public/README.md) · [MJCF](research/n1_public/station.xml). Inspect three cameras and 24 sensor channels at time zero without external assets.

Run a timed grasp and deliberate release with the 14 native actuators. The offline judge should pass only the hold script. These checks are separate from N1-Maker.

```sh
uv run --frozen python -m research.n1_public.task demo outputs/grip
```

## 02 · Embodied Harness

System 2 takes the latest observation every 200 simulated milliseconds while System 0 keeps moving. A timed-out action triggers replanning. On loss, the adapter reacquires the object in the same scene. There is no default task deadline. After closure the evaluator checks the sealed record against the frozen task.

### MCP and Skills

The [MCP server](server.py) exposes tools to an assistant over the Model Context Protocol. [Manufactory Skills](skills/manufactory-sim/SKILL.md) specify when to use them, when to ask for review and what evidence to keep. Use the Skill on its own or connect MCP below.

The [embodied Harness design note (中文)](skills/manufactory-sim/references/embodied-harness.md) follows a dropped pin through three stages. The Harness contains both the brain (System 2, action selection) and the cerebellum (System 0, motion and touch feedback).

- **Execution.** Create a review with `indexing_world`. Use `indexing_run` for the frozen positioning script only after explicit approval and a request to run.
- **Independent evaluation.** Use `indexing_score` or [line score](skills/manufactory-sim/scripts/judge.py) to verify the revision, replay the trace and recompute errors. Generate an offline report if needed. Incomplete evidence stays unscored.
- **Learning.** The separate [System 0 trainer](skills/manufactory-sim/scripts/harness.py) isolates source episodes, masks failed actions and compares candidate weights against the original. It requires PyTorch and [authorized multisensor data](skills/manufactory-sim/references/system0.md). The synthetic exercise tests only the offline training procedure. A single-axis trace cannot train the real model. The full control loop remains unverified.

### Optional personal install for Codex

Copy the complete [Skill directory](skills/manufactory-sim/SKILL.md) into your agent's skill folder. For a fresh personal Codex installation in a POSIX shell, run the following. Keep an existing installation separate.

```sh
mkdir -p "$HOME/.agents/skills"
test -e "$HOME/.agents/skills/manufactory-sim" || cp -R skills/manufactory-sim "$HOME/.agents/skills/"
```

Restart the host, then try this prompt with footage you are allowed to share.

> $manufactory-sim Model the bench, printer and inspection zone. The bench is 760 mm high. Label estimates and missing dimensions, show both views and wait for review.

For standalone use, the installed folder includes the scripts, [case format](skills/manufactory-sim/references/case-format.md) and a synthetic gripper exercise. Use this environment or install its scripts/requirements.txt in a Python 3.12 virtual environment. A fresh example requires no footage.

```sh
SIM=skills/manufactory-sim/scripts/sim.py
uv run --frozen python "$SIM" example cases/grip
uv run --frozen python "$SIM" review cases/grip
uv run --frozen python "$SIM" status cases/grip
```

Open review.html and inspect the views. Only import an explicit human decision using `decide cases/grip --file "$DECISION"`. After approval and a request to execute, use `trial cases/grip` with the same script. This tests a scripted lift, hold and release. [Experiment guidance](skills/manufactory-sim/references/experiments.md) explains the scoring windows. Changed inputs require fresh review.

### Connect MCP

Add this stdio entry to the client, replacing the directory with the absolute checkout location. The client must be able to find uv, Blender and FFmpeg. Set BLENDER to an executable path if necessary.

```json
{"mcpServers":{"manufactory":{"command":"uv","args":["--directory","/path/to/Manufactory","run","--frozen","python","server.py"]}}}
```

[Robot selection by task, access and changeover](skills/manufactory-sim/references/robot-fit.md)

1. Check `runtime_check`. Use `open_upload` on the same computer. Send the returned video ID to `inspect_video`. The host sees the brief and sampled frames. Redact sensitive material beforehand. A local upload does not guarantee local inference.
2. Use [scene investigation](skills/manufactory-sim/references/discovery.md) and `scene_review` to compare actions and changeovers across SKUs. Resolve questions and let the user confirm the latest brief. Pass `scene_revision`, `decision="confirm"` and their `user_reply` to `draft_world`. Scope confirmation permits drafting only. The host interprets frames and supplies dimensions, scale and evidence to `draft_world`. Inspect `world_view` and the technical review. The default is [fixtures only](robot/empty.xml). Set FACTORY_ROBOT to the absolute path of [scene.xml](robot/scene.xml) for the example robot. Custom trusted MJCF requires compatible base, home pose and cameras. Recheck joints, sensors and clearances.
3. Download the human decision from the review. Set WORLD_ID and DECISION to the returned ID and file path. With default storage, run the following command.

```sh
uv run --frozen python skills/manufactory-sim/scripts/sim.py decide "$HOME/.manufactory/worlds/$WORLD_ID" --file "$DECISION"
```

4. Check `world_status` and `task_preflight`. Pick-and-place execution and judging are unavailable. For requested inspection of an approved revision, `deploy_sim` opens a paused local session, `observe_sim` reads available cameras and sensors and `close_sim` releases it. No hardware commands are issued.
5. Optional `asset_download` and `asset_list` handle authorized direct HTTPS CAD files up to 64 MiB. Inspect rights, format and scale manually. Keep worlds, decisions, downloaded files and review pages private. FACTORY_HOME and FACTORY_CAD override storage directories.

## 03 · Experiments and reproduction

Run from the checkout in a fresh output location. The first command starts MuJoCo. The second tests the evaluator on synthetic samples.

```sh
uv run --frozen python research/hand/bench.py outputs/contact
uv run --frozen python skills/manufactory-sim/scripts/sim.py episode demo outputs/check --variants place drop push violation assembly_error
```

**Live physics** · The [two-pad bench](research/hand/README.md) moves a cube. The normal run places it. Early release loses it at 977 ms. **Replay** · Inspect sealed samples with a receipt without advancing physics. **Synthetic checks** · One of five should pass. The counterexamples cover pushing, dropping, violation and incorrect assembly order. See [commands and adapter](skills/manufactory-sim/references/episodes.md) for MCP `episode_demo` and `episode_review`.

### Offline inspection and project tests

```sh
uv run --frozen python assembly02.py
uv run --frozen python skills/manufactory-sim/scripts/sim.py case
uv run --frozen python -m unittest discover -s tests -v
uv run --frozen python smoke.py
```

[N1 v3.2.3 · cross-view search, control, Lite weights and offline evaluation](research/n1/README.md)

## 04 · Designing a hand for general grasping

**What did the fingers touch?** Fingers pressing against one another can generate touch signals. Identify the target before scoring grip, lift, hold, transport and placement. In a flat-table pin study, the baseline controller missed all 20 attempts. The housing can hit the table before the pad reaches the pin. More friction alone cannot close that gap.

**From full wrap to an L pad.** Concentrate contact on the face and tip. A tapered nail reaches low edges. Force and torque at the root help distinguish an edge from a blocked approach. Vision relocates the part while touch can flag pressure loss in transit. Reacquire, grip and stabilize without erasing the earlier drop. [Base hand](research/hand/design.py) · [N1 CAD and reproduction scope](research/hand/README.md)

### Flagship case · 自举manufactory

The name means using machines to build more machines like themselves. [自举manufactory](examples/assembly02/README.md) retains the technical ID Manufactory-Sim and studies print retrieval, assembly and inspection. The two experiments use different geometry and acceptance rules. Their scores stay separate.

### Assembly from loose parts and offline inspection

Supervised run `assembly02` attempted to assemble PathOn V3. Two interfaces earned equivalent fastening receipts. Only the board stayed within tolerance over the final two seconds. The housing drifted 3.816° and the servo tipped over. Relative to the uninstalled J7, 0/23 parts passed the overall fit check. Function remains unverified.

With Python 3.12 alone, run `python3 assembly02.py` from the full project root. Expect `"geometry": "incomplete"`. Alternatively, use the first command below or MCP's `assembly02_report` to recheck the [summary measurements](examples/assembly02/measurements.json) offline. Matching the [expected result](examples/assembly02/expected.json) confirms the calculation. The assembly remains incomplete. The original trajectories, research controller and third-party models are omitted, so you cannot replay the full experiment.

### Optional BH-03i equipment experiment

[Five supervised records](examples/equipment/README.md) document the attempt to assemble a third hand using two others. Cell passed equivalent fastening and retention for 3/3 prefabricated modules in one episode. Maker required part retrieval, assembly, six driven screws, load and release in the same run. All four episodes fell short. One ended at a revision change, one lost a pin and failed both re-grasps, and two stopped under overload. The selected records cannot reproduce the runs or establish autonomous manufacturing.
