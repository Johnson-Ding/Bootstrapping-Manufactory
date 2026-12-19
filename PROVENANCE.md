# Provenance / 来源

[N1-Public-01 · standalone primitive inspection cell / 自建基础几何独立工位](research/n1_public/README.md) · Separate from N1-Maker / 与原版分开验收。

Project code, documentation and original examples are available under [Apache-2.0](LICENSE). This grant excludes third-party assets. See the [release inventory](research/README.md).

项目自有代码、文档和自制示例采用 [Apache-2.0](LICENSE)。第三方资产不在授权范围内。参见[发布清单](research/README.md)。

## Product and examples / 产品和示例

- Manufactory Skills and the MCP server come from the project's workcell authoring tools. The fixed-fixture and equipment demos use primitive geometry. [Robot generator](robot/build.py) · [Skill](skills/manufactory-sim/SKILL.md). 工位工具、技能和 MCP 服务来自项目代码。固定设施及选配设备示例使用基础几何。
- The [homepage](homepage/index.html) adapts the supplied bilingual design. Its opening illustrations and the README cover use independently modeled generic equipment, rendered in Blender Cycles. The layout and door angle refer to a simulated door test. The two-reel printer, articulated arms, parallel jaws, ribbed part, tools and backdrop were built from primitives and curves with procedural materials. These images illustrate spatial relationships only. 主页改编自所提供的双语设计。首图与 README 配图参考门操作仿真的空间关系和门角度。双料盘打印机、双臂、平行夹爪、带筋工件、工具和背景由基础几何与曲线独立构建，使用程序材质，仅供示意。
- The technical section shows Blender and MuJoCo views of the same optional equipment demo. Rebuild it with `uv run --frozen python demo.py --equipment`. The two pin diagrams are original schematics. The page uses system fonts. 技术段落的双视图来自同一版选配示例。横销故障图为自绘示意图，页面使用系统字体。

## Research summaries / 研究汇总

[自举manufactory](examples/assembly02/README.md) (Manufactory-Sim) uses recorded maxima and receipt flags from supervised run `assembly02`. The operator and the post-run audit had different access to simulation state. The run was incomplete. The [BH-03i experiment in the same case](examples/equipment/README.md) covers five supervised episodes. Revision and run aliases identify the included records. Private source identifiers and the mapping are retained separately. Run `python3 assembly02.py` to verify the included measurement digest and compare the recomputed report with [expected.json](examples/assembly02/expected.json).

自举manufactory（Manufactory-Sim）按监督实验 assembly02 的误差最大值和回执复核未完成的装配。操作端和事后验收端的真值权限不同。同一案例另列五轮 BH-03i 选配设备监督结果。摘录采用本地版本与回合代号，原始索引及映射另存。离线命令校验随附输入并复算报告，无法复演完整实验。

No third-party meshes, raw trajectories, training data, third-party weights, recordings or fonts are bundled. Python packages are resolved from PyPI via [uv.lock](uv.lock). Blender, FFmpeg and uv are separate tools. Each dependency has its own terms. Check rights before sharing any imported CAD, footage or generated review.

未随附第三方网格、原始轨迹、训练数据、第三方权重、录像或字体。Python 依赖从 PyPI 安装，Blender、FFmpeg 和 uv 另行提供，各自适用其条款。分享导入素材或生成的审核页前，请核实使用权限。

## 0.2.0
[Public contact bench and N1 accessory](research/hand/README.md) · [Synthetic episode fixtures and adapter](skills/manufactory-sim/references/episodes.md). The accessory is generated from project dimensions without external geometry. The two-pad benchmark uses MuJoCo primitives. Its measurements are unrelated to the supervised case.

[公开接触台与 N1 指端附件](research/hand/README.md)采用自有尺寸及基础几何，未引入外部模型。台架结果与监督装配案例分开核算。

[N1 v3.2.3 sources, Lite weights and station inventory / 源码、权重与工位清单](research/n1/README.md)

## Studio

[Public workcell](studio/public_cell.js) geometry, ranges and camera placement were authored from primitives for the interactive preview. The motion study is scripted. No vendor meshes, private captures or workcell recordings are distributed. Three.js is included under its MIT license in the built HTML. See the [local adapter guide](studio/README.md) and [asset inventory](research/n1/README.md) before using external models.

公开整机由基础几何构建，使用自编动作、示意行程和虚拟相机。外置工位文件及其截图、证据不随项目发布。请按各素材来源核实本机使用权限。
