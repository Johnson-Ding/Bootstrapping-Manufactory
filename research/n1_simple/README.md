# N1 Simple 1 · Bimanual snap-fit assembly / 双手卡扣装配

Simulation research snapshot. Read [the task criteria](CONTRACT.md) and
[the skills](SKILLS.md), then follow execution in [home.py](home.py) and
independent control replay in [audit.py](audit.py).

The full development replay reproduced 10/10 checks over 97,530 steps using
a high-level planner test double. The recovery test stopped at extraction.
The online Astra integration check covered only 600 ms of simulation.
None establishes autonomous completion in a formal run.

This subset cannot run standalone. The original environment requires authorized
N1 assets and frozen M4lite weights from revision
`5394724faba8c505ed2d67b242d0fb2aa73e95df` or identical cached inputs
verified by [prepare.py](prepare.py). Local launchers, recordings, scores,
assets and weights are excluded. Use the complete frozen environment for
a fresh formal Home run and a separate offline audit.

## Integrity / 文件核验

- Source revision / 源提交 `caa574937a6a650f6e74e8f72529af1012bf268a`
- `experiments/n1_simple/` → `research/n1_simple/`
- 16 Python files, CONTRACT.md and SKILLS.md are byte-identical to the source.
- Original SHA256SUMS covers the full internal freeze including its own README.
  Its SHA-256 is `c704a8d7b54bbec6b7e372e1869825380d95e8e69905452da63a7b4ccad7356b`.
  Verify the public files from this directory with the separate manifest.

```sh
shasum -a 256 -c PUBLIC.sha256
```

本目录保留原版 16 个 Python 文件、任务判据、技能说明和原始清单。
公开版另写了本说明，请用 PUBLIC.sha256 核对。原清单对应完整冻结包，
其中的本机脚本、原说明、内部证据均未随包发布。模型资产和权重需另备，
由 prepare.py 核验。正式轮只能在完整环境从 Home 新开，结束后独立回放判分。

开发回放的 97,530 步使用高层计划测试替身，10 项检查通过。
恢复短测止于取件，真实 Astra 接入只测了 600 毫秒仿真时间。
这些记录不能证明自主装配成功。
