# N1 supervision and touch · 监督与触觉

Source snapshot for simulation research. The controller uses asynchronous supervision, tactile corrections and an independent post-run evaluator. Both local seating and withdrawal checks failed. No formal assembly result is reported.

源版本为仿真研究快照，涵盖异步监督、触觉修正和独立赛后判分。两组局部入座撤手检查均失败，不计正式成绩。

## Mapping / 版本映射

- Source commit `5394724faba8c505ed2d67b242d0fb2aa73e95df`, directory `experiments/n1_supervision/` → `research/n1_supervision/`. Same filenames and bytes for all 22 Python modules, SKILL.md, freeze and SHA256SUMS.
- Original SHA256SUMS digest `e26c2977df5cf9a06c0f9054d0f2f9e8cbf68a89e7d0e8a4c9a06eea214ec637`. This manifest covers the full source environment. PUBLIC.sha256 covers this distribution.
- Excluded from the original 28 entries are N1.zip (third-party scene assets), best.pt (original training checkpoint), run (local launcher) and source.json (internal provenance). No recordings or trial evidence are included. See [asset inventory and numeric export](../n1/README.md). The public substitute station and numeric export are not drop-in replacements.
- 原清单保留完整摘要。公开包缺少四项原始依赖，不能用于原工位物理回归、正式执行或复核原始成绩。不要运行 freeze 重写清单。

## Offline checks / 离线验证

From this directory in an isolated environment with Python 3.12.16, MuJoCo 4.1.0, NumPy 2.5.5, PyTorch 2.15.0 and Pillow 13.0.0, run the following. No account or external inference is needed for these unit checks.

```sh
shasum -a 256 -c PUBLIC.sha256
python -B -m unittest -v regression.Unit
```

The complete frozen environment also ran three physics regressions with test doubles. Live supervision separately requires an authenticated Codex CLI with access to the configured model and sends observations to the provider. Keep private data out of these requests.
