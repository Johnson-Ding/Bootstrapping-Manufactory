# N1 v3.2.3 · search and retention / 搜索与持握复核

Source freeze (SHA-256 of the full internal manifest) `736e325cbbc789ce8061f864e711c1d326094c78bc2e4e19183eccede6ba4f69`. This is a component revision. Skills/MCP remains 0.2.0. The public SHA256SUMS covers the portable subset and uses repository-relative paths.

The transfer policy checks clearance in stages and requires fresh separation evidence before lateral scanning. Replanning excludes failed wrist targets at the same state. Cancellation events record the input source. For a simulated plant, mix in servo.TransferAdapter, implement inverse returning joint targets and position error in metres, and call limit_transfer(cmd, prev, closing) each control tick after trim and before final limits. Endpoint checks do not certify the swept path.

搬运策略分段检查净空。撤腕后需观察到分离再横向搜索，重规划时排除同一状态下失败的腕部目标。取消事件记录输入来源。仿真适配器混入 servo.TransferAdapter，实现 inverse 返回关节目标与以米计的位置误差，每步在指令微调后、最终限幅前调用 limit_transfer(cmd, prev, closing)。端点可达不保证沿途无碰撞。

Intermediate-state regression stopped at pre-insertion. Recovery involved collisions. Regrasp and assembly remain unverified. This is not a scored trial.

中途状态回归仅到预插入，恢复过程出现碰撞，重抓和装配尚未验证，不计正式成绩。

After closure, require at least 200 ms of stable evidence before advancing. Feed 3–4 mm and raise 3 mm per step for up to two steps, then lift in stages. Check retention again at action boundaries. During closure pass the adapter’s balanced flag, side, measured finger angles (flex) and mode-masked loads to inference.trim.

闭合后至少稳定 200 毫秒再前送。每段前送 3 至 4 毫米并抬腕 3 毫米，最多两段，然后分段上提。动作结束时复查持握。闭合时向 inference.trim 传入适配器的 balanced 标记、左右手、实测指角 flex 和按模式屏蔽后的载荷。

Recovery yaw is computed from the head pivot. At either stop, scan targets fan inward within ±0.50 rad. Camera-based scans count only distinct, fresh views confirmed at the requested angle. Scoring and integrity checks are unchanged. Fusion reacquisition and dynamic lift remain unverified.

重搜从头部转轴计算偏航，接近两端时向内展开，目标保持在正负 0.50 弧度内。有相机反馈时只计入新鲜、到位且不重复的视角。判据和完整性校验不变。尚未验证融合重定位与动态抬升。

冻结版本与公开子集的清单不同。执行循环沿用 v3。头部 RGB-D 提供分段侧面，两个不同机位的重叠观测产生候选，当前掌部相机射线再确认。只有手掌信号时继续找视角。原轨迹在 1318 ms 首次对准，这个时间来自封存回放，不能证明抓取成功。

The search targets a specific 84 × 32 × 30 mm grip at a known orientation. Input is a calibrated 320 × 240 RGB-D head view and two RGB palms. Use `perception.observe(..., wrists=...)` with right and left calibrations (position in metres, rotation and vertical field of view in degrees). A head baseline of at least 10 mm, compatible partial faces and a current palm match are required. Head history expires after 2400 ms, candidates after 1200 ms. Palm-only observations may guide a scan. Alignment at 1318 ms in the archived replay does not demonstrate a physical grasp.

Run in the checkout with Python 3.12, NumPy and a POSIX shell. 在项目根目录执行。公开用例以合成观测覆盖遮挡、时效、误交卷、超时重规划、原地重抓和分段判分，不读取私有画面或启动机器人。

```sh
shasum -a 256 -c research/n1/SHA256SUMS
uv run --frozen sh research/n1/env.sh
```

The controller clears the return lip before lifting. It checks blade and wrist motion together, pauses for review on ambiguous evidence and reacquires the handle near its last observed position after loss. These signals guide control only. The offline judge scores independently.

控制器先移出回钩，再抬升。通过刃部和手腕的相对运动复核持握，出现疑点时暂停复查，失持后根据最近位置重新定位手柄并重抓。控制信号不参与赛后独立判分。公开合成回归 27 项，冻结源回归 38 项，两者均不代表动态抓取成功。

The 27 portable checks differ from the 38 offline source checks. The latter use the original simulator, sealed frames and calibration. The fixture supplies ideal observations without physics. No assembly score follows from the synthetic sequence. The adapter owns the world and must implement observation, servo and event ports. No default episode deadline. Action timeout returns to planning. A completion request still requires independent inspection.
