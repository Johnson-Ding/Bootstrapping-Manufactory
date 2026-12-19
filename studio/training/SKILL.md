---
name: manufactory-training
description: Train a local Studio transfer policy, compare paired cases, or tune System 0 on approved trajectory windows. Use for 纠错训练、配对复测、System 0 轨迹微调.
---

# Manufactory Training

Run from this extracted directory. Keep user data local. Never connect to hardware. Write outputs only in fresh directories.

## Studio correction and evaluation
Use Node.js 22 or later. No npm install is required. For a built-in example run

```sh
mkdir transfer-demo && node scripts/cli.js < sample.json > transfer-demo/candidate.json
```

Inspect the JSON before reporting success. For user input replace sample.json with integer mass (100–600 g), mu (friction times 100, 18–65), offset (−25 to 25 mm), limit (8–24 N) and force (2–24 N). This fixture uses the default three-finger reference only. A rejected label yields rejected with the failure reason. Do not import a rejection as a policy.
Open https://johnson-ding.github.io/manufactory-site/studio/#lab or choose 移载训练与复测 in a local Studio, then 载入 for candidate.json. The full-body preview and its tool selection are separate from this transfer task. Report base_pass and next_pass out of 48 plus improvements and regressions from rows. The sample should yield 12 and 36. This is analytic ridge fitting on one example with a visible development grid. It does not prove generalization or physical success.

## Optional offline System 0
For PyTorch training follow [the tensor and checkpoint contract](system0.md). Verify provenance before loading any factory. Use separate dependencies and outputs. Report offline metrics separately. Do not promote checkpoints automatically.
