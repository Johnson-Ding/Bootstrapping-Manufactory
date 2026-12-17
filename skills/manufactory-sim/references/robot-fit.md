# 工位与机器人选型 / Robot fit

2026-12-17 · 公开案例与产品资料抽样。用途是筛选仿真候选。案例来自不同工件和节拍，不能直接比较宣传数字。下列判断是工程推导，具体型号、成本与现场安全仍需验证。

## Five decisions before drafting

1. **Where does the work happen?** Separate transport, point-of-use manipulation and inspection. Bring parts to a fixed station if practical. Add mobility when moving the load or serving dispersed equipment actually saves time. Include docking, traffic, queueing and charging.
2. **What is the hardest motion?** Follow the tool through approach, grasp, process, release and recovery for each extreme SKU. Specify orientation, obstacles, reference frames, clearances and simultaneous contacts. Compare the simplest feasible mechanism against one alternative.
3. **What changes?** Distinguish recipe, grip and process changes. Compare new parameters, exchangeable jaws, complete tool changes, adaptive hands and fixture changes in that order when applicable. Test suction on real surfaces, jaw access and part marking. Require in-hand reorientation or varied contacts to justify a dexterous hand. Require two independently moving contacts that cannot be replaced by a fixture to prioritize dual arms.
4. **What rules a candidate out?** Check the full loaded trajectory including cables, payload plus end tooling, offset center of gravity, inertia, tolerance stack, forces and worst-case cycle. Check dust, washdown, cleanliness, temperature, hazardous areas and personnel access. Treat unknown limits as open. A collaborative arm still needs application review with the actual tool, part and fault recovery. No production sign-off from this workflow.
5. **Does it pay across the mix?** For each option compute occupied seconds per good part = (sum of actual cycle seconds + non-overlapping setup, recovery and blocked seconds) / accepted units. Use the same order mix and shift. Report worst SKU, first-piece checks, intervention rate and tooling cost separately. Compare with today's manual or fixture-assisted baseline. Example only: 100 good units at 5 s plus two 300 s changes take 11 s/unit. At 7 s with two 60 s changes the alternative takes 8.2 s/unit. Recalculate for long runs.

## 场景对照与证据

| 现场特征 | 优先比较 | 改选条件与证据 |
| --- | --- | --- |
| 规则大台面、长行程、上方可架梁 | 直角坐标龙门与地轨机械臂 | 跨距、挠度、吊装空间或侧向进刀可能改变方案。[Festo 龙门](https://media.festo.com/media/2908_documentation.pdf#page=26) |
| 小件水平转运、垂直压装 | SCARA 与直线模组 | 需要倾斜入孔、绕障或翻面时比较六轴。[A3 小件装配](https://www.automate.org/robotics/blogs/ways-to-select-small-assembly-robots-for-robotic-automation)、[Yamaha 装配单元](https://global.yamaha-motor.com/business/robot/download/catalog/pdf/2024_PR_CATALOG_202401_PE.pdf#page=147) |
| 轻件随带连续到达 | 视觉跟踪 Delta 与分度送料 | 核对抓取窗口和换型损失。装箱和整箱上垛应分开算。[ABB 食品包装线](https://new.abb.com/news/detail/105540/cstmr-pretzel-maker-uses-abb-robots-to-double-packing-productivity) |
| 机床内取放、侧向接近、复杂姿态 | 固定六轴与改变工件朝向的夹具 | 核对门、卡盘、退刀路径和换料时间。[FANUC 多品种原型加工](https://www.fanucamerica.com/case-studies/high-mix-low-volume-prototype-shop-achieves-lights-out-manufacturing-with-robotic-automation) |
| 频繁换型或人工补料 | 单臂加换指、双夹爪或快换工具 | 一臂双夹爪可交换毛坯和成品，但不能独立控制两个腕部。[UR 机加工](https://www.universal-robots.com/case-stories/ft-produktion/)、[SCHUNK 换指](https://schunk.com/us/en/gripping-systems/accessories/bsws-r-pgzn-plus/c/PGR_7219) |
| 一边持续调整支撑，一边装入零件 | 单臂加治具与双臂协同 | 记录两侧独立动作的重叠时间，测试互碰和同步误差。[ABB 单臂点胶](https://new.abb.com/news/detail/80931/cstmr-single-arm-yumi-cobot-speeds-up-assembly-at-ge-healthcares-prototype-line)、[双臂 YuMi](https://www.abb.com/global/en/areas/robotics/products/robots/collaborative-robots/dual-arm-yumi) |
| 整袋、重箱、多层堆叠 | 专用码垛臂与六轴搬运 | 最高层、最远角、重心和包装变形决定可用范围。[KUKA 袋装码垛](https://www.kuka.com/en-us/industries/solutions-database/2016/07/solution-robotics-certech)、[埃斯顿空调码垛](https://www.estun.com/jdhy/210.html) |
| 混箱订单、托盘跨站周转 | 固定拆码垛站配 AGV 或 AMR | 先分开验证堆叠稳定性和运输接口。[XYZ 混箱订单](https://www.xyzrobotics.com/news/random-mixed-case-palletizing-japan-3pl)、[MiR 托盘运输](https://mobile-industrial-robots.com/cases/valeo) |
| 多台分散机床都需抓放 | 移动机械臂与固定臂加送料车 | 工位同时要料、对接误差和二次定位会吃掉共享收益。[越疆 CNC](https://www.dobot-robots.com/insights/case-studies/agv-loading-and-unloading-of-cnc-machines.html)、[OMRON 移动操作](https://robotics.omron.com/products/mobile-robots/mobile-manipulator/) |
| 跨层巡检或人工作业空间 | 固定传感器、轮式与足式巡检 | 验证可达观察点与漏检，不能从巡检推出搬运能力。[Spot 巡检](https://bostondynamics.com/case-studies/digital-transformation-at-nestle-purina/) |
| 既有人体工位难改，任务跨多个界面 | 人形作为对照，基线为轮式移动操作或固定站 | 逐项证实通行、载荷、续航与恢复优势。料箱搬运案例仅支持该任务。[Digit 在 GXO](https://www.agilityrobotics.com/content/digit-moves-over-100k-totes) |

跨类别复核依据包括 [UR 末端负载说明](https://www.universal-robots.com/manuals/EN/PDF/SW5_26/user-manual-UR30-PDF_online/718-786-00_UR30_User_Manual_en_Global.pdf#page=111)、[OSHA 机器人应用风险评估](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4) 和 [A3 节拍分析](https://www.automate.org/robotics/industry-insights/optimizing-robot-cycle-time-when-every-fraction-of-a-second-costs)。按项目所在地核对适用要求。

## How to use the screen

Set profile for the limiting operation. Split transport and manipulation if the line contains both. Use unknown for missing facts. For a narrowly scoped what-if study, name every assumed value in assumptions and ask the user to confirm those exclusions.

- task = planar, conveyor (light high-rate picks), long_bed, spatial, pallet, transport, mobile_pick, inspection or unknown.
- access = fixed (one base), floor (travel required), stairs (level changes) or unknown.
- support = fixture, independent (one moving grip), simultaneous (independent active contacts), or unknown.
- change = stable, recipe, grip, process or unknown. people = shared, separated or unknown.

Run `python "$(dirname "$SIM")/robot_fit.py" scene.json` for a shortlist or read fit from scene_review. The screen proposes a class from declared inputs. It cannot infer a robot model from footage or test physical limits. Return the baseline, candidate, alternative, decisive observation, rejection test and missing measurement in the user's language. Put unresolved design decisions into questions. Present no more than three at a time. Do not remove a question to force approval. Confirm scope before modeling. Reopen the review if the operating profile changes.

## 多 SKU 例子

先问“差异最大的两款换型时，换的是程序、抓取面还是整套工序？放手前由什么承托？能否提供带时间和尺寸参照的一次换型？”若只改抓宽且定位座可保留，先比较单臂共用夹具与换指。若一侧必须持续调姿，另一侧同时插入，再比较双臂。只看到缩略图时，不估算轨迹或宣称一台机械臂足够。
