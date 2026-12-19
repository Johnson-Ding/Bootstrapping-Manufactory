# Studio · RB-Y1A

[Rainbow Robotics rby1-sdk](https://github.com/RainbowRobotics/rby1-sdk/tree/dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1/models/rby1a/mujoco) · [LICENSE](LICENSE) · [NOTICE](NOTICE)

Copyright 2024–2025 Rainbow Robotics. Distributed under Apache 2.0. The same attribution, license and notice are included in the standalone Studio HTML and the copy inside the general Skill.

The [converter](build.py) reads the pinned public v1.0 MJCF tree, 29 visual geometry declarations and 72 OBJ files. It checks the combined digest of these 102 inputs, keeps the 34 chassis, arm, sensor, head and parallel tool links, and replaces the free base with planar drive controls. It welds duplicate points, simplifies dense surfaces, separates hard edges and packs positions, normals and indices into [robot.json](robot.json). The browser reconstructs the links using Studio materials, a demonstration pose, virtual cameras and an optional three-finger end effector.

The [hand](../public_cell.js) follows the project’s [BH-03i design](../../research/hand/design.py) with simplified sockets, bent fingers, pads and thumb turntable. The [bench](../workshop.js), printer, feed unit and loose tools are modeled from primitives. The preview does not run collision checks, validate grasping, reproduce historical scores or send hardware commands.

公开版保留 RB-Y1A 关节树和可视件，采用减面、量化和材质替换。三指手、打印工位和零件单独建模，装配细节与本机外置模型有差异。演示仅做运动学预览，行驶、转向和相机视角均为可视化功能。

## Optional rebuild

From the repository root, set SDK to a separate checkout of the SDK revision below. The application and tests use the checked-in display model without requiring that checkout or the converter dependencies.

```sh
test "$(git -C "$SDK" rev-parse HEAD)" = dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1
uv run --no-project --python 3.12 --with numpy==2.5.5 --with fast-simplification==0.2.0 python studio/rby1/build.py "$SDK"
(cd studio && npm ci && npm test && npm run build)
python3 package_skill.py
shasum -a 256 downloads/manufactory-{sim,training}.zip > downloads/SHA256SUMS
```
