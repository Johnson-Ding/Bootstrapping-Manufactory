# N1 Simple — Real-time bimanual simulation / 实时双手装配仿真

This snapshot keeps the [previous task](../n1_simple/) separate. Planning and
periodic supervision use separate background channels. An observation sampled
every 200 ms does not imply a new model decision every 200 ms. See
[the contract](CONTRACT.md), [controller](home.py), [batch runner](batch.py)
and [independent replay](audit.py).

One online Astra **development** run passed 10/10 checks in 110.690 simulated
seconds (110.694 seconds of wall time during execution). Of 556 samples, 546
were not dispatched. The short online probe and two injected-fault runs have
different scopes. All four sealed records were replayed independently. None
counts toward the five formal trials or establishes physical robot performance.

## Source mapping / 来源

- Frozen revision `2c9e7aec43fdb2904199567a0e3b31a4d76c3b9d`
- `experiments/n1_realtime/` → `research/n1_realtime/`
- 21 Python files, CONTRACT.md and SKILLS.md are unchanged.
- SHA256SUMS identifies the complete internal snapshot, including the original
  README, wrappers and evidence. Its SHA-256 is
  `b6392588dcfd597e17afbb443b06025a7c850e6afdfd76e21800e44009e7ecbc`.

Verify this public directory with the separate manifest.

```sh
shasum -a 256 -c PUBLIC.sha256
```

The public source subset cannot run the formal batch alone. It omits local
launchers, evidence, recordings, N1 assets and M4lite weights. The full
environment requires authorized inputs matching [prepare.py](prepare.py).
Keep the full-source verification in batch.py intact.

实时版把计划和周期监督放到两个后台通道。每 200 毫秒采样一次，不能据此推断模型每次都参与决策。
一次在线 Astra 开发回归通过 10 项检查。另有一次在线短测和两次故障注入，
四份封存记录均经独立回放核对，均不计入正式五轮，也不代表真机成绩。

本目录保留 21 个 Python 文件、任务判据、技能说明与原始清单，另附公开说明和独立清单。
请用 PUBLIC.sha256 核验公开文件。正式批次须使用完整冻结环境，保留原始校验。
