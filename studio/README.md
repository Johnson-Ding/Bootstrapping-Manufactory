# Real2Sim-Manufactory Studio

双击 Studio.html，离线运行。index.html 是构建模板。全景、手部、俯视可切换，拖动旋转，滚轮缩放。WebGL 不可用时退回二维。仅本机内存，关闭前导出 JSON。无需登录，无远程控制。

1. 初始在调试台。点击定位首错，观察夹持不足。选择 15 N，预演后记录纠错。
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

Run `python studio/training/build.py` from the repository root before the Studio build to refresh the standalone training ZIP embedded in the download button. After building, run `python package_skill.py` and refresh both checksums. The trainer uses Node.js 22+ for the paired transfer example and optionally PyTorch for local System 0 training. Contact drafts are browser-local and excluded from exports.
