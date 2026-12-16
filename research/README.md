# Reproduction guide / 复现指南

[N1-Public-01 · standalone primitive inspection cell / 自建基础几何独立工位](n1_public/README.md) · Separate from N1-Maker / 与原版分开验收。

[English](../README.md) · [中文](../README.zh-CN.md) · [Apache-2.0](../LICENSE)

Run from the project root in a disposable checkout with Python 3.12 and uv. The optional training dependencies include CPU-capable PyTorch and Stable-Baselines3. Use a fresh output directory. Only load trusted local policies and Python factories.

在新的源码副本根目录执行。训练可选依赖包括 PyTorch 和 Stable-Baselines3。请用空输出目录，仅加载可信的本地模型和 Python 脚本。

```sh
uv sync --locked --extra training
uv run --frozen --extra training python research/building/run_building.py --prompt '工厂产能不足，在1楼造一台新机器人'
uv run --frozen --extra training python research/building/train_rl.py --task factory_assembly --timesteps 512 --save-dir outputs/policies
uv run --frozen --extra training python research/building/train_rl.py --task home_bulb --timesteps 512 --save-dir outputs/policies
uv run --frozen --extra training python skills/manufactory-sim/scripts/harness.py demo outputs/toy
uv run --frozen --extra training python -m unittest discover -s tests -v
```

- [Unit-02](building/run_building.py) uses a local rule planner and a generated three-floor MuJoCo world. It exports a blueprint and activates a second robot by script. The example directly places parts and switches visibility. It cannot establish contact-only assembly or autonomous replication. [PPO](building/train_rl.py) measures five evaluation episodes before and after training with a fixed training seed of 77. A 512-step smoke run can fail all five. Only the home task has an optional policy path in the mission. The separate [System 0 demo](../skills/manufactory-sim/references/system0.md) uses synthetic sensor windows.
- 三层工厂示例用本地规则生成蓝图并按脚本激活第二台机器人，包含直接设置位姿和显隐，不能证明靠接触完成装配或自主复制。两项 PPO 练习用种子 77，训练前后各评测五轮。512 步只验证流程，可能全部失败。任务脚本仅支持加载居家策略。System 0 演示另用合成窗口。
- [BH-03i CAD generator](hand/design.py) uses CadQuery 2.8 separately. Run in an empty directory to generate meshes, STEP files and a static overlap report. [Hinged](hand/bh03_exam.py) and [fixed-open](hand/bh03_open_exam.py) Maker judges require compatible scenes. [System 0 architecture](stage2/net.py) defines the five-output research network for aligned sensors. These are source references. The tests check screw criteria and tensor shapes. Full scenes, training corpora and checkpoints are absent.
- BH-03i 自制几何生成器需另装 CadQuery 2.8，在空目录执行。两种门工位的考官需要匹配场景。研究网络给出五输出模型定义。测试覆盖螺钉判据与网络形状，未复现全场景训练。

## Evidence and exclusions / 证据与未发布项

| Material / 材料 | Scope / 范围 |
|---|---|
| [自举manufactory](../examples/assembly02/README.md) | Recalculate recorded measurements only. Supervised, incomplete, 0/23. No PathOn V3 design files, derived geometry, renders or sensor tapes. 仅复核监督实验测量值，整机未完成。排除受限设计、衍生几何、画面及轨迹。 |
| [BH-03i](../examples/equipment/README.md) | One supervised Cell episode, 3/3 modules. Maker 0/4. The 100 Hz traces, control samples and images remain separate pending review of robot and workstation assets. 监督回合与掉销、过载等失败均保留，原始轨迹、动作和图像另审。 |
| Weights / 权重 | PPO policies can be retrained locally. CompactS0 depends on a pretrained ResNet-18 and historical sensor data. Later adapters depend on prior models, synthetic demonstrations and correction labels. [N1 Lite](n1/README.md) is independently trained and includes numeric weights. Images and raw training sets are excluded. PPO 可本地重训。独立训练的 N1 Lite 已提供数值权重，其他模型及原始数据未收录。 |

Third-party packages and tools retain their own terms. No operator conversations or approvals are included. 第三方工具及依赖分别适用各自许可，未包含操作者对话与审批。
