# 自举manufactory · 用两只手装出第三只 / Can two robot hands build a third?

[Manufactory Skills](../../README.md) · [中文入口](../../README.zh-CN.md) · [Input / 输入](measurements.json) · [Expected / 预期](expected.json) · [Evaluator / 复核程序](../../assembly02.py)

**自举manufactory** is the flagship case for Manufactory Skills. Its technical ID is Manufactory-Sim. In the BH-03i experiment, three prefabricated modules passed in one supervised run. None of four full builds passed. The offline check below covers a different assembly task in the same case. Use the summary measurements from supervised run `assembly02` to recheck the scores offline. The original trajectories, research controller and third-party models are omitted, so this package cannot replay the full experiment.

**自举manufactory** 是 Manufactory Skills 的标杆案例，技术标识为 Manufactory-Sim。“自举”指用已有设备制造同类设备。BH-03i 实验中，一轮三个预制模组通过，四轮完整制造均未通过。下方离线复核针对同一案例中的另一项装配任务。随附的监督实验编号为 `assembly02`，可用测量汇总离线复核评分。原始轨迹、研究控制器和第三方模型未随附，无法复演完整实验。

The revision and component labels below identify this extraction. The measurements and receipt flags are unchanged. 版本号与零件名采用随附摘录的标识，测量值与回执保持原样。

[BH-03i equipment experiment / 同一案例中的 BH-03i 选配设备实验](../equipment/README.md) · Scores are separate from assembly02. 两组实验各自验收。

## Offline inspection / 离线复核

Expected fields / 预期字段　`"geometry": "incomplete"` · `"functional_acceptance": "unverified"`

From the project root with Python 3.12, even without MuJoCo, graphics or a network connection. 在项目根目录运行，仅用 Python 3.12 标准库。

```sh
python3 assembly02.py
```

The default command checks the input SHA-256 and compares every output field with the saved result. Exit 0 means the inspection matches the record. The assembly remains **incomplete**. MCP exposes the same check through `assembly02_report`. It accepts no paths and cannot change a world.

默认命令核对输入 SHA-256 和完整预期输出。退出码 0 表示复核结果一致，**整机装配仍未完成**。MCP 的 `assembly02_report` 运行同一检查，不接受路径，也不修改工位。

| Interface / 接口 | Receipt / 回执 | Peak mm | Peak ° | Local screen / 局部复核 |
| --- | --- | ---: | ---: | --- |
| Board → plate / 电路板与安装板 | Yes | 1.209 | 0.358 | Pass / 通过 |
| Housing → plate / 掌壳与安装板 | Yes | 0.337 | 3.816 | Angle / 角度超限 |
| Spread servo → housing / 展开舵机与掌壳 | No | 23.424 | 140.912 | No lock, both limits exceeded / 未锁定且两项超限 |

## What is being checked

The embodied Harness contains both the brain (System 2, action selection) and the cerebellum (System 0, motion and touch feedback). This design is separate from what the supplied measurements verify.

The historical task used an RB-Y1 simulation to retrieve a print and assemble PathOn V3 from loose parts. In a single 294.01 s episode, Astra supervised the action sequence. System 0 handled motion and touch feedback. The operator had head and wrist images, proprioception, six touch channels and simulated receipts. Pose truth was used for post-run measurement. These summaries cannot establish autonomous operation or enforce sensor isolation.

After removing the cover and closing the door, the robot lost the gear and later relocated a slipped plate. A failed housing lock blocked progress. When automatic recovery failed, the operator re-grasped step by step. The servo then tipped and recovery failed. The 23 stops include checks and protective stops. They are not a retry count. Printing was accounted for without bed adhesion. There were no simulated threads or powered electronics.

1. **Trigger.** Designated face contact, ≤2 mm, ≤3° and 0.5 s stable after letting go enable a compliant constraint at the actual pose. Read the recorded receipt as input. No contact history is reconstructed.
2. **Retention.** For this local screen require the receipt and both limits throughout the final two seconds. The historical report supplies maxima rounded to three decimals. A lock can drift. The housing illustrates why both measurements matter.
3. **Whole geometry.** Independently apply the same inclusive limits to each of 23 parts relative to J7 over the last 201 samples at 100 Hz. J7 was not installed. Thus 0/23 is compatible with one local pass. These maxima are relative to a different body. Do not add the counts.
4. **Function.** Even 23/23 would establish geometry only. Fixture-free retention, wiring, powered opening and holding 30 g for 2 s followed by active release remain unverified.

## 实验与边界

具身 Harness 内含大脑 System 2 和小脑 System 0，分别负责动作决策和运动触觉反馈。这是研究设计，随附的测量汇总无法验证整个架构。

历史任务用 RB-Y1 仿真从打印机取件，再从散件组装 PathOn V3。294.01 仿真秒内，Astra 监督并分步调度，System 0 负责运动与触觉反馈。操作端可见头腕图像、本体状态、六路触觉和模拟回执。物体真值用于事后测量。汇总无法独立证明传感器隔离或自主运行。

取盖板并关门后，齿轮脱手，安装板滑落后重新定位。掌壳首次未锁定，工序检查阻止继续。自动返工失败后，操作者分步重抓并取得回执。舵机侧翻后恢复失败。23 次停顿包含检查和保护，不能视为重试次数。打印仅作核算，未模拟热床黏附、真实螺纹或通电。

1. **触发。** 指定面接触，误差 ≤2 mm 且 ≤3°，松手稳定 0.5 秒后在实际位姿启用柔性约束。回执取自记录，未重算接触过程。
2. **保持。** 此处局部复核同时要求回执和末两秒两项最大误差达标。原报告的局部最大值保留三位小数。掌壳锁定后仍发生偏转。
3. **整体。** 另以尚未装入的 J7 为参照，按 100 Hz 末 201 个采样的最大误差，对 23 件逐件应用同一组含边界阈值。0/23 与一个局部通过并不矛盾，两个基准不能混算。
4. **功能。** 即使 23 件都达标，也只说明几何通过。撤除夹具后保持、接线、通电开合及夹持 30 g 两秒后主动释放均未验证。

## Try a counterfactual / 修改一项测量

Copy the input outside the package. Change only the housing's local `max_deg` from 3.816 to 3.0. 把输入复制到项目外，仅将掌壳相对安装板的局部角误差改为 3.0 度。

```sh
python3 assembly02.py "$COPY"
```

Expect `modified input`, two local passes and still 0/23. This is a sensitivity check. It is not a new run. 预期局部通过数变为 2，整体现状仍为 0/23。修改只检验评分规则，不产生新回合。

[Sources and scope / 来源与范围](../../PROVENANCE.md)
