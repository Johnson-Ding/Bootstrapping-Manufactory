# N1-Public-01 · standalone inspection cell / 独立工位

## Grip-01 · timed grasp and independent replay / 定时抓取与独立复核

Use the full repository and fresh output directories. No display or training extras required. 安装 Git 和 uv 后执行以下命令。每次使用新的输出目录，无需显示器或训练依赖。

```sh
git clone https://github.com/Johnson-Ding/Bootstrapping-Manufactory.git
cd Bootstrapping-Manufactory
uv sync --locked --python 3.12
uv run --frozen python -m research.n1_public.task demo outputs/grip
```

Expect one pass in two scripted checks. Both lift at 1000 ms. The hold script reaches 500 ms of stability at 1499 ms. The release script loses opposition at 1184 ms. These are regression examples, not a success-rate estimate.

预期两个脚本一过一失。两者均在 1000 毫秒达到抬升条件。正例在 1499 毫秒持稳满半秒，反例在 1184 毫秒失去对向夹持。时间为锁定环境中的复核参考，不用于估计成功率。

Run and score separately with the same locked engine. Save the receipt independently. It checks integrity, not authorship. 分开执行和判分时请单独保管回执。回执可核对完整性，不能证明来源。将 hold 换为 release 可运行反例。

```sh
PIN=$(uv run --frozen python -m research.n1_public.task run outputs/single --variant hold | uv run --frozen python -c 'import json,sys; print(json.load(sys.stdin)["receipt"])')
uv run --frozen python -m research.n1_public.task score outputs/single --receipt "$PIN"
```

[Grip-01](protocol.py) adds a free 60 g block on a stand between the right fingers. The [clock policy](grip.py) moves two arm joints and three fingers, holding the other nine actuators at home. Only time and the selected script drive the commands. The 2.2 s duration applies to this fixture alone. No Lite inputs or sensor feedback are used.

工位在右手指间增加一个由支架承托的 60 克自由块。控制器按时间驱动两个臂关节和三个手指，其余九路保持初始目标。脚本长 2.2 秒，仅适用于这个预摆任务。无需传感反馈或 Lite 网络。

The public Harness freezes the task and records commands and positions every millisecond. The [offline judge](judge.py) replays commands in MuJoCo, checks recorded positions and computes contacts independently. Thumb force and the combined opposing fingers must each exceed 0.1 N for 100 ms. The unsupported block bottom, center and hand must rise at least 15 mm with relative drift at most 8 mm. Maintain this for the final 500 ms without losing opposition after lift.

公共 Harness 冻结工位与考题，每毫秒记录控制和位置。独立裁判从头重放控制、校验位置并重新计算接触。拇指与另两指合力分别连续 100 毫秒超过 0.1 N 后，物块须脱离支撑，底面、中心与手均抬升至少 15 毫米，手物相对漂移不超过 8 毫米。最后 500 毫秒必须持续达标，抬起后不可失去对向夹持。默认不生成视频或报告。

## Base cell / 基础工位

[Download self-contained MJCF / 下载单文件工位](https://raw.githubusercontent.com/Johnson-Ding/Bootstrapping-Manufactory/main/research/n1_public/station.xml) · [Generator / 生成器](build.py) · [Sensor adapter / 传感器](station.py)

The XML loads by itself in MuJoCo 4.1.0. It contains only primitives and solid colors. The Python adapter uses this repository's [BH-03i](../../robot/scene.xml) and [N1 observation interface](../n1/perception.py). No SDK, CAD download, texture directory, model weights or training environment is needed.

仅下载 station.xml 即可用 MuJoCo 加载工位。使用传感器接入命令时请下载完整仓库，在源码根目录执行。无需内部路径、SDK、外部网格、纹理或训练权重。

## Load and inspect / 加载与检查

```sh
uv sync --locked --python 3.12
uv run --frozen python -m research.n1_public check
uv run --frozen python -m research.n1_public build --out outputs/public-cell.xml
uv run --frozen python -m research.n1_public sensors --mode vision
uv run --frozen python -m research.n1_public sensors --mode fusion25
```

Build refuses to overwrite an existing file. Check uses forward kinematics at home. Camera capture requires a working OpenGL context. A desktop inspection window is optional. On macOS use `uv run --frozen mjpython -m research.n1_public view`. On other desktops use `uv run --frozen python -m research.n1_public view`. Neither command advances the physics clock.

构建只写新文件。初态检查无需显示器，读取图像需要可用的 OpenGL 环境。桌面查看使用上方对应系统的 view 命令。检查和读取均停在 0 毫秒。若驱动提示深度缓冲精度受限，仅将结果用于连通性检查。

## Sensors / 传感器

```python
from research.n1_public.station import Station, NAMES

cell = Station()
print(cell.check(), NAMES)
frame = cell.sense("fusion25")
obs = frame["observation"]
print(obs.ms, obs.hands["right"].load, frame["rgb"].shape)
```

- RGB uint8 [3,240,320,3] in head, right palm, left palm order. Head depth in metres [240,320]. Each camera provides world position in metres, rotation and vertical field of view in degrees. TCP positions in the N1 observation are millimetres. Joint angles use radians.
- 三路 RGB 依次为头部、右掌、左掌。头部深度和标定位置单位为米，视场角单位为度，工具中心位置单位为毫米，关节角单位为弧度。
- Channels 0–5 are face loads and 6–11 are tip loads, each ordered right then left, f1, f2, thumb. Channels 12–17 are right f1 root force and torque, 18–23 left f2. Force is in N and torque in N·m. Root readings include structural loads. Fusion sums face and tip and clips each digit to 25 N. Vision returns zeroes for all 24 channels. The full simulator is accessible to the caller, so use the frame interface for policy inputs.
- 前 12 路为指腹和指尖，后 12 路为两处甲根的三轴力和三轴力矩。视觉模式屏蔽全部压力和力矩，融合模式向抓取接口提供六个合计并限幅的指端载荷。原始甲根信号包含结构载荷。颜色检测仅供接口检查，可能把背景识别为零件。

## Scope / 边界

The rig uses the public 14-actuator robot, two added nail proxies, L pads, a flat table, open build bay, three loose modules, a pin, coupon, weight and original blunt paddle. The room and tool are independent geometry. No original room meshes, printer internals or licensed vendor geometry are embedded. See [SDK source and local verification](../n1/README.md#station-inventory--工位来源) for the historical station.

基础工位的检查命令只验证构建、加载和观测。原版的 33 维机器人状态、运动学、相机视角、工具外形与装配约束均不同。不可将公开工位的自由物体位姿拼入 Lite 输入，也不可套用原任务回执。原版裁判拒绝本工位版本。Grip-01 不评估原版策略、负载或装配成功率。

Do not pad the 14 joint measurements with free-body poses to feed the 33-coordinate Lite network. The original controller and evaluator require the original kinematics and scene. Base inspection produces no task receipt. Keep Grip-01 results separate from N1-Maker.

```sh
N1_RENDER=1 uv run --frozen python -m unittest tests.test_public_cell tests.test_public_grip -v
```

Omit N1_RENDER on machines without OpenGL to skip only the camera test. 无 OpenGL 时去掉 N1_RENDER=1，仅跳过相机测试。
