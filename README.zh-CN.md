# Real2Sim-Manufactory

从真实场景到虚拟世界，从仿真走向自主制造。

[English](README.md) · [本地主页](homepage/index.html) · [来源与 Apache-2.0 许可](PROVENANCE.md)

[主页](https://johnson-ding.github.io/manufactory-site/) · [下载源码](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/archive/refs/heads/main.zip) · [Skills 校验值](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/blob/main/downloads/SHA256SUMS) · [训练与复现](research/README.md)

**从一段现场视频开始。** 用实测尺寸校准台面，在仿真里检查机器人够不够得到、夹不夹得住、松手后工件停在哪里。没有现场素材也可以先跑下面的定位台和抓取对照。

[下载 Skills ZIP](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/raw/main/downloads/manufactory-sim.zip) · [随附副本](downloads/manufactory-sim.zip) · [复制给 Claude Code](#怎么下载) · [手动试跑](#快速入门) · [看自举manufactory](examples/assembly02/README.md)

[整机 Studio](https://johnson-ding.github.io/manufactory-site/studio/) · [下载 Training Skill](https://github.com/Johnson-Ding/Real2Sim-for-Manufactory/raw/main/downloads/manufactory-training.zip) · [移载训练与复测](https://johnson-ding.github.io/manufactory-site/studio/#lab)

公开版采用[轻量化 RB-Y1A 模型](studio/rby1/README.md)、自建 BH-03i 三指手与打印工位，支持行驶、逐轴调姿、末端选配与回放。仅作运动学预览，无碰撞检测、动力学或硬件指令。移载训练独立运行。

![工位上的两条机械臂朝向打开玻璃门的打印机](homepage/workcell.jpg)

*工位仿真示意重建，由 Blender Cycles 离线渲染。通用设备和打印件单独建模，与下方可运行示例和监督实验的模型不同。*

**本机 Studio**　安装 uv 后，在完整仓库根目录运行 `uv run --frozen python skills/manufactory-sim/scripts/studio.py`。浏览器会打开本机调试台，可保存实验并复跑 MuJoCo 正反例。也可以直接让 Agent「用 manufactory-sim 打开本机 Studio」。[操作说明](studio/README.md)

## 01 · 部署工厂仿真环境

### 怎么下载

把[技能包](downloads/manufactory-sim.zip)放进新的空项目，文件名保持为 manufactory-sim.zip。完整源码解压后可直接从 downloads 文件夹取包。技能包包含脚本、练习与离线复核数据，MCP 服务需完整项目。

在这个项目打开 Claude Code，把下方指令粘贴到**对话输入框**。复制只取得文字，仍需发送并审核工具请求。仅在当前项目安装，不改全局设置。

```text
请检查当前目录的 manufactory-sim.zip，仅在本项目 .claude/skills 中安装，遇同名目录就停止。先说明依赖并等我确认，再用 uv 和 Python 3.12 运行技能的 line demo 合成定位练习，说明 PASS 和 FAIL 的判定依据。
```

项目内的入口为 `.claude/skills/manufactory-sim/SKILL.md`。安装后可在该项目新会话输入 `/manufactory-sim`。已在断网隔离环境验证 Claude Code 识别技能，未验证在线模型自动安装。只提供获准分享的素材。

### 快速入门

准备 uv、Python 3.12 和 unzip。渲染报告另需 MuJoCo OpenGL 环境和 PATH 中的 Blender 5。首次运行会下载依赖。无需 Claude Code、视频或机器人也可试跑。若尚未安装，在仅有 ZIP 的空项目中用 POSIX 终端运行以下命令。若已安装，设置第一行变量后只执行最后一行。复跑请更换输出目录。

```sh
SKILL=.claude/skills/manufactory-sim
test ! -e "$SKILL" &&
  mkdir -p .claude/skills &&
  unzip -n manufactory-sim.zip -d .claude/skills &&
  uv run --no-project --python 3.12 --with-requirements "$SKILL/scripts/requirements.txt" python "$SKILL/scripts/sim.py" line demo first-station
```

查看终端中的两轮结果。仅在需要图文报告时追加 `--report`。直线台的第二段目标为 430 mm，末 200 ms 须保持在 ±1 mm 内。两次运行分别指令 430 mm 和 420 mm，预期前者显示 PASS（通过），后者显示 FAIL（超差）。两份都出现说明练习按预期运行。样例使用固定脚本和理想编码器，不代表自主训练或实机验收。复跑请换新目录。

[工位、设备与任务配置](skills/manufactory-sim/references/indexing.md) 可分别复用。自定义工位先交人工审核，确认后再按请求运行。

### 用完整项目搭建工位

按[建模与审核步骤](skills/manufactory-sim/references/authoring.md)解读现场视频，用已知尺寸校准可编辑的 MuJoCo 工位。分开记录实测值、估算值和待确认项。先搭固定设施，再接入兼容的机器人或工具。冻结工序、对象、目标、容差、保持时间与预算，由人确认具体版本。视频采样不能自动恢复被遮挡的几何。

### 固定设施和选配双臂

在项目根目录运行。准备 Python 3.12、uv 和可用的 MuJoCo OpenGL 环境。双视图需将 Blender 5 加入 PATH，视频处理和冒烟测试还需要 FFmpeg 与 ffprobe。首次安装会下载依赖。

```sh
uv sync --locked --python 3.12
uv run --frozen python demo.py --native
uv run --frozen python demo.py
uv run --frozen python demo.py --equipment
```

每次运行均新建工位。打开输出的技术审核页查看尺寸、多相机画面、漂移与接触检查，再打开最后一行的路径。第一条示例仅提供 MuJoCo 预览，后两条可切换同一姿态的 Blender 和 MuJoCo 视图。前两套工位只有固定设施，第三套选配简化 BH-03i 双臂与掌心相机。示例工件均固定。静置 0.35 秒的预检无法证明可达性、排除所有固定体重叠或验收工艺。

[独立运行 N1-Public-01 工位](research/n1_public/README.md) · [单文件 MJCF](research/n1_public/station.xml)。无需外部资产，可在初态读取三路相机和 24 路传感器。该工位不计入原实验成绩。

用 14 路原生执行器运行定时抓取和主动松手两个脚本。独立判分应仅通过持稳正例。

```sh
uv run --frozen python -m research.n1_public.task demo outputs/grip
```

## 02 · 具身 Harness

System 2 每 200 毫秒接收最新观测，System 0 持续执行。动作超时触发重规划，脱手后由适配器在当前场景重新定位和抓取。默认不设任务时限。策略声明完成后，裁判才按冻结条件检查封存记录。

### MCP 和 Skills

[MCP 服务](server.py)通过模型上下文协议向智能助手提供工具，[Manufactory Skills](skills/manufactory-sim/SKILL.md)规定调用顺序、人工审核与证据要求。可先独立使用技能，或按下方配置接入 MCP。

[具身 Harness 设计说明](skills/manufactory-sim/references/embodied-harness.md)用横销失握解释三个环节。具身 Harness 内含大脑 System 2 和小脑 System 0，大脑选择动作，小脑负责运动和触觉反馈。

- **执行**。用 `indexing_world` 生成待审工位。收到明确批准和运行请求后，调用 `indexing_run` 执行冻结的直线台脚本。
- **独立验收**。用 `indexing_score` 或 [line score](skills/manufactory-sim/scripts/judge.py) 校验版本和轨迹，重算误差。可生成离线报告。缺失证据保留为未验收。
- **学习**。单独用 [System 0 微调脚本](skills/manufactory-sim/scripts/harness.py)按来源回合隔离训练和回归数据，屏蔽失败动作，复测纠正后的候选权重。需要 PyTorch 和[获准的多传感器数据](skills/manufactory-sim/references/system0.md)。合成样例只验证离线训练流程，直线台轨迹不能直接训练真实小脑。完整控制闭环仍待验证。

### 可选 · Codex 个人安装

完整复制 [Skill 目录](skills/manufactory-sim/SKILL.md) 到客户端技能目录。以下 POSIX 命令适用于首次安装 Codex 个人技能，会跳过已有同名目录。

```sh
mkdir -p "$HOME/.agents/skills"
test -e "$HOME/.agents/skills/manufactory-sim" || cp -R skills/manufactory-sim "$HOME/.agents/skills/"
```

重启客户端，在具备视觉能力的会话里附上获准分享的视频，试用以下指令。

> $manufactory-sim 台面实测高 760 mm。请搭建工作台、打印机与检测区，标注估算值和待复测尺寸，展示双视图并等我确认。

独立安装包含脚本、[工位格式](skills/manufactory-sim/references/case-format.md)与合成夹持练习。可复用项目环境，或用 Python 3.12 虚拟环境安装技能目录的 scripts/requirements.txt。以下练习无需视频，目录须为新目录。

```sh
SIM=skills/manufactory-sim/scripts/sim.py
uv run --frozen python "$SIM" example cases/grip
uv run --frozen python "$SIM" review cases/grip
uv run --frozen python "$SIM" status cases/grip
```

先查看 review.html 和相机图。取得明确的人工决定后，用同一脚本的 `decide cases/grip --file "$DECISION"` 导入。仅当该版本获批且用户要求执行，才使用 `trial cases/grip` 验证脚本抬升、保持与释放。[实验说明](skills/manufactory-sim/references/experiments.md)列出验收窗口。输入变更后需要重新审核。

### 连接 MCP

在客户端 stdio 配置中填入以下条目，将目录换成实际项目绝对路径。客户端需能找到 uv、Blender 和 FFmpeg。必要时用 BLENDER 指定可执行文件。

```json
{"mcpServers":{"manufactory":{"command":"uv","args":["--directory","/path/to/Manufactory","run","--frozen","python","server.py"]}}}
```

[按工序、通行和换型选择机器人](skills/manufactory-sim/references/robot-fit.md)

1. 运行 `runtime_check`，在同一台电脑打开 `open_upload` 的链接，把视频编号交给 `inspect_video`。连接的模型可收到需求与采样帧。请事先脱敏，本地上传不保证本地推理。
2. 先做[场景调研](skills/manufactory-sim/references/discovery.md)，用 `scene_review` 梳理不同产品的动作和换型。解决疑问，等用户确认本版范围后，将 `scene_revision`、`decision="confirm"` 和用户原话 `user_reply` 传给 `draft_world`。此次确认只允许建模。客户端解读画面后向 `draft_world` 提交尺寸、比例和证据。检查 `world_view` 和技术审核页。服务默认[只建工位](robot/empty.xml)。将 FACTORY_ROBOT 设为 [scene.xml](robot/scene.xml) 的绝对路径即可接入示例双臂。更换可信 MJCF 时须适配基座、初始姿态与相机，重查关节、传感器和间隙。
3. 从审核页下载本人决定。将 WORLD_ID 和 DECISION 分别设为工位编号和决定文件路径。默认存储下运行以下命令。

```sh
uv run --frozen python skills/manufactory-sim/scripts/sim.py decide "$HOME/.manufactory/worlds/$WORLD_ID" --file "$DECISION"
```

4. 检查 `world_status` 和 `task_preflight`。当前未接入抓放执行器和考官。获批后如需查看，`deploy_sim` 加载暂停的本地仿真，`observe_sim` 读取可用相机与传感器，`close_sim` 释放会话。没有硬件指令。
5. 可选的 `asset_download` 和 `asset_list` 管理获许可的 HTTPS 直链 CAD，单件不超过 64 MiB。人工核对授权、格式和尺度。请私下保管工位、决定、下载和审核页。可用 FACTORY_HOME 与 FACTORY_CAD 更改存放目录。

## 03 · 实验工具与复现

在源码根目录执行，输出目录须为空且尚未创建。第一条启动 MuJoCo，第二条只检查合成样本的评分。

```sh
uv run --frozen python research/hand/bench.py outputs/contact
uv run --frozen python skills/manufactory-sim/scripts/sim.py episode demo outputs/check --variants place drop push violation assembly_error
```

**实跑** · [双垫接触台](research/hand/README.md)用同一套夹垫搬运方块。正常组完成放置，提前松开组在 977 毫秒脱手。**回放** · 用回执读取封存的采样，不重新模拟。**合成检查** · 预期五组一过，四个反例分别测试推移、掉落、违规和装配顺序。通过 MCP 调用 `episode_demo` 和 `episode_review`，详见[命令与适配接口](skills/manufactory-sim/references/episodes.md)。

### 离线复核与项目测试

```sh
uv run --frozen python assembly02.py
uv run --frozen python skills/manufactory-sim/scripts/sim.py case
uv run --frozen python -m unittest discover -s tests -v
uv run --frozen python smoke.py
```

[N1 v3.2.3 · 跨视角搜索、控制、Lite 权重和独立判分](research/n1/README.md)

## 04 · 为通用抓取设计灵巧手

**夹住了什么？** 手指互相挤压也能产生触觉信号。先确认接触的是目标，再检查对向夹持、离开支撑、持稳、搬运和放置。平桌横销测试中，原控制器的基线组 20 次全部夹空。指壳可能先碰桌，单纯增加摩擦不能补足指腹与桌面的间隙。

**从全包到 L 形。** 把接触面集中在指腹和端部。薄甲片探向低矮边缘，甲根测力和力矩，用来区分探边与受阻。视觉负责重新定位，触觉可提示搬运时失压。掉落后重新接近、夹取和持稳，保留上次脱手证据。[基础手](research/hand/design.py) · [N1 指端 CAD 与可复现范围](research/hand/README.md)

### 旗舰案例 · 自举manufactory

“自举”指用已有设备制造同类设备。[自举manufactory](examples/assembly02/README.md) 沿用技术标识 Manufactory-Sim，研究双臂取件、装配和验收。两个实验使用不同几何和考题，成绩分开报告。

### 从散件装配到离线复核

监督实验 `assembly02` 尝试组装 PathOn V3。两处取得等效紧固回执，末两秒仅电路板局部通过。掌壳偏转 3.816°，舵机侧翻。相对尚未装入的 J7，整体几何通过 0/23，功能未验收。

在完整项目根目录仅用 Python 3.12 运行 `python3 assembly02.py`，预期看到 `"geometry": "incomplete"`。也可用下方首条命令或 MCP 的 `assembly02_report` 对[随附测量汇总](examples/assembly02/measurements.json)离线复核。[预期结果](examples/assembly02/expected.json)一致表示复核成功，装配仍未完成。未附原始轨迹、研究控制器或第三方模型，无法复演完整实验。

### BH-03i 选配设备实验

[五轮监督记录](examples/equipment/README.md)考察用两只手装出第三只手。Cell 的 3/3 是同一轮内三个预制模组达到等效紧固和保持标准。Maker 要求同轮完成取件、装配、六颗螺钉紧固、带载和释放，四轮均未通过。一轮换版封存，一轮横销掉落且两次重抓失败，另两轮过载停机。随附的是记录摘录，不能据此复演或证明自主制造。
