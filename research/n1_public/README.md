# N1-Public-01 · standalone inspection cell / 独立工位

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

本工位只验证构建、加载和观测。原版的 33 维机器人状态、运动学、相机视角、工具外形与装配约束均不同。不可将公开工位的自由物体位姿拼入 Lite 输入，也不可套用原任务回执。原版裁判拒绝本工位版本。完整控制策略、物理抓取、负载和装配成功率均未在此工位评估。

Do not pad the 14 joint measurements with free-body poses to feed the 33-coordinate Lite network. The original controller and evaluator require the original kinematics and scene. No task is executed, no trial receipt is generated and no results may be pooled with N1-Maker.

```sh
N1_RENDER=1 uv run --frozen python -m unittest tests.test_public_cell -v
```

Omit N1_RENDER on machines without OpenGL to skip only the camera test. 无 OpenGL 时去掉 N1_RENDER=1，仅跳过相机测试。
