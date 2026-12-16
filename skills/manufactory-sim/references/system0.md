# Embodied Harness · System 0 trajectory tuning

The embodied Harness contains both the brain (System 2, action selection) and the cerebellum (System 0, motion and touch feedback). This is the research design. The demonstration exercises only offline tuning of a synthetic System 0 substitute. It runs neither System 2 nor a closed control loop.

This optional CPU trainer updates a local PyTorch state dictionary using already aligned trajectory windows. No model, footage or training records ship with the skill. It only evaluates offline predictions. Online performance, sensor provenance, valid permissions and safe actuator limits require separate checks.

From the skill directory, use a separate Python 3.12 environment with the script requirements and PyTorch. This fixed test uses 144 synthetic windows and a five-output linear model that ignores the images.

```sh
python -m pip install -r scripts/requirements.txt torch
python scripts/harness.py demo ./toy
```

To use a compatible local model, provide a trusted Python factory with a zero-argument `S0()`. The factory executes locally as code. Load only permitted, trusted model inputs. The trainer loads CPU tensors using weights_only and strict state keys, keeps the base untouched and requires a fresh output folder. It runs AdamW with seed 77, gradient norm 1 and fixed epochs, then reloads both checkpoints. No selection, deployment, external calls or automatic promotion occurs.

```sh
python scripts/harness.py fit "$BASE" "$PACK" "$INDEX" ./candidate --factory "$MODEL" --epochs 4 --lr 0.00012
```

## Contract

Supply a numeric NPZ archive without object arrays. Use sensor-only inputs from the current or earlier tick. Prepare aligned windows with your trusted recorder before training. The indexing demo measures a single axis and cannot supply these channels.

- `x[N,9,39]` contains nine successive states of 33 proprioceptive and six force channels. Repeat the first state for missing initial history. `view[V,10,48,64]` is uint8, three RGB cameras and one depth plane scaled linearly from 0–2 m to 0–255. `idx[N]` maps each window to its latest available view.
- `y[N,7]` holds three residual targets in mrad or three 99 sentinels, then clearance label, clearance mask, slip label, slip mask. Labels and masks are binary. A failure row always drops action supervision. Only masked hazard labels train on failures. Mark corrected actions separately and require independent confirmation. Unverified interventions must remain masked. Preserve the same origin across all branches and derived windows.
- INDEX is a JSON array in archive order. Each entry covers n contiguous windows. Example entry `{"origin":"episode-08","split":"train","kind":"correction","approved":true,"n":16}`. Kinds are success, failure, correction. Use train, history and holdout, all nonempty with scored actions. Derive origins from a private recorder manifest. The optional val flag prevents training on previously held-out windows. Disjoint origins, image indices and exact observation duplicates are checked. A false origin or prior exposure of the base model cannot be detected reliably. Keep independent holdout episodes unseen by both models.
- The factory returns a model mapping (view, x) to three residuals and two logits. Fit masked mean absolute residual error, with reference labels clipped to ±3 mrad, and 0.38 times each available masked binary cross entropy. Keep the same prediction clip ±2.5 mrad, zero hazard threshold and sigmoid clearance scale of 22.5 mm for both evaluations. See comparison.json for input, trainer and candidate hashes, sample counts, errors, seeds and hyperparameters. Treat missing hazard labels as unverified.

Review both evaluation partitions and any failure regressions. Keep the new candidate.pt, comparison.json, base weights, index and all traces private. This test gives no closed-loop success rate.
