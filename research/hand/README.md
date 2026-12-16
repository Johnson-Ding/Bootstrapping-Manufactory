# Contact bench and N1 / 接触实验与 N1

Run at repository root with Python 3.12 and uv. Choose new output paths. The bench requires only MuJoCo and NumPy. No footage, external CAD, training or display required.

在项目根目录用 Python 3.12 和 uv 执行。每次使用新目录。接触台只需 MuJoCo 和 NumPy，无需摄像头、外部模型或显示器。

```sh
uv sync --locked --python 3.12
uv run --frozen python research/hand/bench.py outputs/contact
uv run --frozen python -m unittest discover -s tests -p test_bench.py
```

[bench.py](bench.py) specifies the XML environment, scripted position policy and contact measurement. Two sliding pads squeeze a free 40 g cube. The policy gets only time and the chosen release schedule. At each millisecond the recorder measures the cube, pad midpoint and forces on the cube. Pad-to-pad contact earns no credit. This small scene has no obstacle or assembly rules. Its empty violation list cannot certify safety. The [grader](../../skills/manufactory-sim/scripts/grasp.py) runs after sealing. In MuJoCo 4.1.0 the reference run produced the following times in ms. The tests check outcomes rather than exact integration timing.

[接触台](bench.py)包含场景、定时位置策略和测量代码。两块滑动夹垫夹取 40 克自由方块。策略只看时间和松开计划，记录器每毫秒读取方块、夹垫中点和作用在方块上的力。夹垫互碰不计分。场景未设障碍或装配违规规则，空违规列表不能证明安全。封存后再由[裁判](../../skills/manufactory-sim/scripts/grasp.py)评分。下表为 MuJoCo 4.1.0 的参考时刻，单位毫秒。

|Policy / 策略|Contact / 接触|Grip / 夹持|Lift / 抬升|Hold / 稳持|Carry / 搬运|Place / 放置|Drop / 脱手|
|---|---:|---:|---:|---:|---:|---:|---:|
|carry|248|347|517|1016|1039|2105|—|
|early|248|347|517|—|—|—|977|

For a local integrity check, substitute a receipt saved from the corresponding trial at run time. Recomputing a digest from a modified folder cannot authenticate it. Replay reads recorded samples and does not start physics. For example, use the early receipt to inspect the loss.

把下方的占位符替换为运行时保存的 early 回执。事后在原目录重新生成摘要无法验证来源。回放只读封存采样，不重新运行物理仿真。

```sh
SIM=skills/manufactory-sim/scripts/sim.py
PIN='REPLACE_WITH_EARLY_RECEIPT'
uv run --frozen python "$SIM" episode score outputs/contact/early --receipt "$PIN"
uv run --frozen python "$SIM" episode replay outputs/contact/early --receipt "$PIN" --at 977
```

## Geometry / 几何

```sh
uv run --no-project --python 3.12 --with cadquery==2.8.0 python research/hand/n1.py outputs/n1
```

[n1.py](n1.py) generates four STEP solids and N1.step in millimetres in a fingertip frame. A 14° taper ends in a 0.5 mm edge. The pad wraps the face and tip. The seat locates the removable nail and the lock approximates a fastener without threads. The script checks solid validity and static pair intersections. It omits the host shell, sensors and dynamics. The [BH-03i base](design.py) exports separately in its working directory. Do not infer fit, load capacity or manufacturing readiness from these files.

[n1.py](n1.py) 在指端坐标系生成四个 STEP 实体及 N1.step，单位毫米。甲片以 14° 收薄至 0.5 毫米，L 形贴片覆盖指腹和端部。安装座定位可拆甲片，锁件简化为无螺纹外形。脚本检查实体有效性和静态相交，未包含外壳、传感器或动力学。[BH-03i 基础手](design.py)在其工作目录独立导出。文件不能证明整手适配、承载或可直接生产。

## Distribution / 分发清单

Apache-2.0 covers project source under the root [license](../../LICENSE). [Locked runtime and training dependencies](../../uv.lock) and optional CadQuery 2.8.0 are installed separately under their upstream licenses. No vendor models or binaries are required by this bench. See [provenance](../../PROVENANCE.md) and the [training guide](../README.md).

项目源码采用根目录 Apache-2.0 许可。运行和训练依赖见锁文件，另选 CadQuery 2.8.0，均单独安装并遵循上游许可。接触台不依赖厂商模型。

The public bench uses a timed controller. N1 v3's site-specific recognition, vision/touch policy, full workcell assets, weights, sensor streams and private examiner are excluded. The public [adapter contract](../../skills/manufactory-sim/references/episodes.md) describes the integration points. Reproducing that full trial requires separately authorized assets and code. No benchmark here validates autonomous hand assembly.

公开台架使用定时控制。N1 v3 专用识别、视觉触觉策略、完整工位资产、权重、传感记录和内部考官未随包分发。通用[适配接口](../../skills/manufactory-sim/references/episodes.md)可用于接入获授权的实现。这里的对照实验不能验证自主装手。
