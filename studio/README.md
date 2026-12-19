# Real2Sim-Manufactory Studio

双击 Studio.html，离线运行。index.html 是构建模板。全景、手部、俯视可切换，拖动旋转，滚轮缩放。WebGL 不可用时退回二维。仅本机内存，关闭前导出 JSON。无需登录，无远程控制。

[整机工作站](https://johnson-ding.github.io/manufactory-site/studio/) 默认显示[轻量化 RB-Y1A](rby1/README.md)，搭配按公开设计重建的双侧 BH-03i 和独立建模的打印工位。使用支持 WebGL 2 和 DecompressionStream 的浏览器。模型内嵌在 HTML，无需联网下载。虚拟镜头、桌面布置及手指行程仅作展示。可操作底盘、腰身、头部、双臂和手指，切换三指与平行二指、打印工位与空场，播放、暂停、拖动或复位 12 秒联动。仅作运动学展示，可能穿模，无动力学、碰撞检测、传感器反馈或硬件指令。原模组需自行提供已获授权的本机包，接入方法见下文。

选择「移载训练与复测」或打开 [训练入口](https://johnson-ding.github.io/manufactory-site/studio/#lab) 可进入独立调试台。「整机工作站」按钮可返回。

1. 在调试台中，点击定位首错，观察夹持不足。选择 15 N，预演后记录纠错。
2. 训练并配对复测。选一条未通过的工况，在同一帧对照 v0 和 v1。模型按质量预测恒定夹持力，带先验的岭回归，不更新视觉或全身控制。每轮拟合全部已记录标签，替换候选及其复测记录，需要保留请先导出。
3. Real2Sim 手工设定质量、摩擦、偏移及耐压，变更会清空当前轮。Sim2Real 仅接受手填的外部结果，每工况每版本一行，人工干预计入分母。快照重新计算仿真，实机记录未经认证。
4. 任务假设总法向力乘摩擦系数须覆盖等效载荷，偏移超过 16 mm 无法夹取，落点公差 12 mm。50 Hz 脚本化动作，工件滑脱后简化自由落下，未模拟碰撞、轮足平衡或手指接触。图中机器人为自建概念模型。48 个公开扰动属于开发集，反复选择参数可能过拟合。Worker 只能运行内置流程，无任意代码安全隔离。
5. 独立复核区使用另一个 MuJoCo 任务。运行下列命令重建检查结果。临时轨迹随运行结束删除。快照没有认证功能，不用于正式判分。

## 从项目根目录运行

Node 22+ 与项目锁定 Python 环境。构建仅在改代码时需要。

```sh
(cd studio && npm ci && npm test && npm run build)
uv sync --locked --python 3.12
uv run --frozen python -m studio.verify_grip
uv run --frozen python -m studio.smoke_lab
uv run --frozen python -m studio.mcp_lab
```

最后一条为独立 MCP stdio 入口，工具 train_transfer。另可直接使用 JSON 进程接口，输出可从页面载入。拒绝的示教只返回 rejected。

```sh
echo '{"mass":360,"mu":32,"offset":0,"limit":19,"force":15}' | node studio/cli.js > sample.json
```

构建包含 Three.js，MIT 许可随 HTML 附带。未嵌入星海图模型、内部实验或客户素材。

## Hardware and jobs

Default RB-Y1 / BH-03i is a schematic project reference. The wheeled-leg option and the wrist cameras only change the rendered geometry. Two-jaw mode clamps the analytic policy to 14 N and ±10 mm versus 24 N and ±16 mm. These are illustrative parameters, not hardware specifications.

The N1 viewer is separate. Run `uv run --frozen python -m studio.export_rig` at the repository root and rebuild to refresh the public fixture. Body transforms sampled every 20 ms plus the loss and hold milestones come from the public MuJoCo scripts. No original research assets or device connection are used.

Each Worker fits once then evaluates 48 paired conditions. Progress and pause operate at condition boundaries. A configuration change preserves previous jobs in this window, starts with fresh labels and never assigns another configuration's result automatically. Cancelled jobs restart from scratch. Closing the page ends all workers. Export each experiment you want to keep. Older lab.1 snapshots default to the previous conceptual chassis without wrist cameras.

## 本机 HTTP

从仓库根目录执行 `uv run --frozen python skills/manufactory-sim/scripts/studio.py`。默认仅监听 127.0.0.1:8765。端口冲突可加 --port 0 自动选取。按 Ctrl+C 停止。仅运行可信项目副本。

完整工程可复跑独立 N1 正反例。仅安装 Skill 时在技能目录运行 `python3 scripts/studio.py`，安装 NumPy 后可运行合成轨迹判分。页面上的训练在浏览器 Worker 内进行。Sim2Real 支持逐项记录或批量导入，数据来自用户。保存到本机覆盖 ~/.manufactory/studio/latest.json，恢复时重算当前实验。任务队列、暂停进度不随快照保存。浏览器体验版不能访问此服务。

## Training Skill

Run `python studio/training/build.py` from the repository root before the Studio build to refresh the standalone training ZIP embedded in the download button. After building, run `python package_skill.py` and `shasum -a 256 downloads/manufactory-{sim,training}.zip > downloads/SHA256SUMS`. For static hosting copy Studio.html as index.html alongside the two ZIPs, with SHA256SUMS using the adjacent filenames. The trainer uses Node.js 22+ for the paired transfer example and optionally PyTorch for local System 0 training. Contact drafts are browser-local and excluded from exports.

## 本机整机工作站

已有授权的外置模型包时，从仓库根目录启动以下命令。默认回环服务仅在显式传入 `--workcell` 时开放模型。需要浏览器支持 WebGL 2。

```sh
CELL="/path/to/authorized.rbcell"
uv run --frozen python skills/manufactory-sim/scripts/studio.py --workcell "$CELL" --port 0
```

- 默认显示整机工作站。点按或长按方向键面板，也可使用 W、A、S、D。拖动视图旋转，滚轮缩放，切换整机视图可跟随底盘。左右手特写跟随腕部位置。
- 原工位配置为 RB-Y1 双臂与两只 BH-03i。控制腰身 6 轴、头部 2 轴、双臂各 7 轴、每手 3 个屈伸轴和拇指转盘。头部与掌心视角沿用模型相机外参和垂直视场，画幅随窗口变化。SDK 平行夹爪每侧两指对向联动，仅保留头部相机。
- 12 秒联动是新编排的运动学演示。可暂停、拖动或复位，手动调节会停止演示。示例从工位坐标 (−0.57, −0.26) m 起步，各关节取原模型初始关键帧。原考场限制底盘沿 X 滑动 ±0.09 m，此处按轮轴位置和轮半径扩展平面差速行驶。没有碰撞、动力学、可达性保证或硬件连接。工位和散件保持静止，手动姿态可能穿模。
- 右上角可返回移载训练与复测。整机视图与原有概念机训练、N1 复核分开，整机选配和姿态不写入训练快照。无外置包时使用内嵌公开模型。
- 仅在本机使用受限网格和截图。外置包经同源 POST 请求读取，不嵌入 HTML、训练导出或技能下载包。不要将本机服务转发到公网。

### 从匹配的私有源文件生成模型包

以下命令仅适用于有配套源文件的工作区。需要 Blender 5.3、锁定的 Python 环境与 Node 项目依赖。三个变量分别指向原工位的 MJCF、SDK 展开后的 RB-Y1A MJCF 和同一工位的 Cycles 场景。场景中机器人对象名须以相应的 MuJoCo geom 编号开头，局部网格须保留编译后 geom 坐标系。使用错误版本会导致部件错配。

```sh
uv run --frozen python -m studio.export_workcell --scene "$SCENE" --sdk "$SDK" --blend "$BLEND" --out "$CELL"
node studio/check_motion.js "$CELL" "${CELL}.poses.json"
uv run --frozen python -m studio.verify_motion "$SCENE" "$SDK" "${CELL}.poses.json"
```

生成器只读取原件，在后台计算网格和分裂法线，按刚体和材质合批。单个 gzip 包以 RBC1、32 位小端 JSON 长度和按四字节对齐的元数据开头，随后依次保存各批次的 float32 位置与法线、uint32 三角索引。保留基础色、金属度、粗糙度与发光，透射玻璃改用透明度。实时灯光、程序木纹和布景与离线渲染有差异。检查脚本比较 Three.js 世界矩阵与两份原模型的 MuJoCo 正向运动学，单独叠加平面底盘位姿，不执行物理步进或读取实验轨迹。
