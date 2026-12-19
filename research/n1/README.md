# N1 v3.2.3 · perception, control and evaluation / 感知、控制与验收

[N1-Public-01 · standalone primitive inspection cell / 自建基础几何独立工位](../n1_public/README.md) · Separate from N1-Maker / 与原版分开验收。

[Version mapping and search limits / 版本与搜索边界](CONTRACT.md) · [Public contact bench / 公开接触台](../hand/README.md)

From the project root with Python 3.12 and uv. 在仓库根目录执行。第一组只使用模拟输入。第二组安装训练依赖，在 CPU 上加载公开权重并用构造的输入验证两个模式。

```sh
uv sync --locked --python 3.12
uv run --frozen sh research/n1/env.sh
uv sync --locked --extra training
uv run --frozen --extra training python -m research.n1.inference
uv run --frozen --extra training python -m unittest tests.test_n1_port -v
shasum -a 256 -c research/n1/SHA256SUMS
```

The first suite exercises decisions with simulated observations. The training extra adds CPU inference and tests the training loop with artificial data. Neither suite performs an assembly. To run actual contact physics without the original station, use `uv run --frozen python research/hand/bench.py outputs/contact` with a new output directory. 公开台架会执行接触物理，使用定时夹垫和方块，不能替代 N1 整手装配实验。

## What is available / 公开范围

- [Perception](perception.py), [search](handle.py) and [policy](brain.py) are project source. The planner uses sensor-derived estimates and a dependency graph. [Runtime](runtime.py) schedules observations, [servo](servo.py) limits motion and [inference](inference.py) provides learned finger corrections and a closure trim. The camera calibration, simulator adapter and actuator mapping must match your own workcell. The original launcher and its machine configuration are excluded.
- 识别、跨视角搜索、工序决策、动作重规划和闭合修正均有源码。更换环境需提供相机标定、传感器顺序、运动学及执行器映射。无默认任务时限，脱手在同场景重新定位。运行器只接受有依据的交卷请求，最终由独立裁判判分。
- [M4 Lite](model.py) has 309,634 trainable parameters. [lite.npz](lite.npz) holds 32 FP32 arrays, including normalization buffers. No serialized Python objects. The model was initialized from scratch on simulation-only pin tasks, without a downloaded backbone. All 3,930 validation windows gave identical CPU outputs before and after conversion. The model is a residual predictor, not the full controller. The original camera alignment helper and other model families are separate.
- Lite 轻量模型从头训练，数据来自独立横销夹具。训练输入由 333 份仿真来源重建，五组数组逐项一致。转换保留参数和归一化缓冲区。视觉模式将整个触觉历史置零，融合模式合并指腹和指尖读数并限幅至 25 N。每轮、每种模式分别新建 Residual。前三个输出换算为弧度修正，另两个是辅助分类输出。未附原始相机帧、标签包、旧权重或操作日志。
- [Offline evaluator](offline.py) checks an independently retained seal digest, file contents and compiled model. It replays controls at 1 ms intervals. A separate copy runs the examiner. Diverging weld states make the physical result unknown. Strict checks retain door requirements. [Segments](segments.py) records each regrasp separately. On two archived 3,900 ms v3 traces (vision and fusion25), all 13 returned fields matched the original evaluator. These were offline comparisons only.
- 离线裁判在封存后重放控制量，核验姿态并单列每次脱手和重抓。两条旧记录的核对不代表新策略已成功抓取。移植版不打开封存清单内的机器路径，也不检查本机旧脚本。操作者需另行复核代码版本、输入来源及回执。仅对可信的本地模型和记录使用以下接口。

```python
# Supply an authorized compiled N1-Maker model and a separately saved SHA-256 of seal.json.
from research.n1.offline import audit
result = audit(run_directory, model, receipt)
```

The required local run contains seal.json, freeze.json, states.bin and events.jsonl. Raw metadata can include machine paths, environment details and typed commands. Do not publish these files unchanged. The public fixture never needs them. 原始封存记录可能带有绝对路径、环境信息和输入命令，公开回归改用合成观测，不分发原件。

## Training / 训练

Use `uv run --frozen --extra training python -m research.n1.train pack.npz outputs/lite` with a fresh output directory and your own compatible simulation pack. Seed 77, batch 256, 24 epochs, AdamW. The original run used MPS. Device choice and collection history affect results. This command trains on supplied data. It cannot regenerate the original pack.

自行采集获授权的仿真数据。按回合分离训练和验证，禁止共享图像索引。训练入口会拒绝重叠视图。原始训练集包含 16,199 个训练窗口、3,930 个验证窗口和 887 组视图。未附数据集，无法逐位重训历史权重。

| Key | Format / 格式 |
|---|---|
| x | float32 [N,9,39] · 33 robot coordinates + 6 pressure channels / 本体与压力 |
| y | float32 [N,7] · three residuals in mrad (99 masks the row), clearance label/mask, loss label/mask / 三指残差及两对标签与掩码 |
| view | uint8 [V,10,48,64] · head, right and left RGB, then head depth clipped to 0–2 m / 三路彩色及头部深度 |
| idx | int32 or int64 [N] · view index / 视图索引 |
| val | [N] · 0 train, 1 validation / 训练与验证划分 |

## Station inventory / 工位来源

The internal label by itself does not determine redistribution. The project code and independently trained Lite arrays in this folder use the repository [Apache-2.0 license](../../LICENSE). External files retain their upstream terms. Only fingerprints are supplied for the historical robot assets here. [Studio](../../studio/rby1/README.md) separately includes an optimized display model from the public SDK.

- **1,079 OBJ** files matched Git blobs at [Rainbow Robotics SDK](https://github.com/RainbowRobotics/rby1-sdk/tree/dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1). Review the upstream [LICENSE](https://github.com/RainbowRobotics/rby1-sdk/blob/dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1/LICENSE) and [NOTICE](https://github.com/RainbowRobotics/rby1-sdk/blob/dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1/NOTICE). Use `python -m research.n1.check_robot /path/to/sdk` on a local checkout of that commit to compare SHA-256 values. This checks files only and cannot reconstruct the scene.
- **137 STL** files split into 101 hand parts, three N1 accessory parts, one project finger, 31 grouped room meshes and one tool. The [base hand](../hand/design.py) and [accessory](../hand/n1.py) have independent generators. The room exports lack per-object attribution. The tool comes from [a third-party scraper design](https://github.com/LandonBayer/3D-Print-Bed-Scraper-and-Mount/tree/1c7354e18db60d1306327d72427af847962fb023). No explicit redistribution grant was located in that revision. Two PNG textures also lack confirmed origin. Use original geometry and procedural materials for a new station and freeze it under a new revision. It will not validate historical receipts.
- 机器人模型可从上述 SDK 指定版本按摘要核对，本研究目录仅提供摘要。[Studio](../../studio/rby1/README.md) 单独随附由公开 SDK 转换的轻量展示模型。137 个 STL 中，101 个手部件、3 个 N1 附件、1 个项目指节均已定位来源。31 个按材质合并的房间网格缺少逐物件来源，第三方铲刀未找到明确分发许可，另有两张纹理尚未确认来源。可用自建几何、程序化材质和公开接触台另建环境，须重新冻结与验收。旧工位的编译摘要、回执和成绩不能沿用。

### Reference digests / 核验摘要

- Original Lite state dictionary · `1274235136de3e4398cc9ec118feb78aa34513d95ca8c6aa40db934bd004895f`
- Training arrays · `8a86e5f45d1af70272d127fa08ae67055e971be8463c7bf332b79d07ba24876b`
- Numeric export · `c8945b093cff5ff202ba7cda80121cc0cd3a89e4c08d173168f7c5b02fc203ca`
