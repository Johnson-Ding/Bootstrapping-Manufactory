"""'Every Asset Is a Function': Parametric Code-as-World Generator.

Inspired by Light Origins' LightNav-0.5 ('Scaling Real2Sim2Real with Code as World'),
every physical asset in Manufactoryville is defined as a typed parametric function
that compiles deterministically into:
  1. High-detail MuJoCo MJCF XML (with articulated sub-geometries, realistic
     materials, safety rails, X-scissor linkages, and egocentric cameras), and
  2. Structured JSON parameter manifests for the 2F R&D studio & interactive 3D viewer.
"""

from __future__ import annotations

from dataclasses import dataclass, asdict
from typing import Any


@dataclass
class ScissorLiftParams:
    family: str = "x_pantograph"
    stages: int = 3
    width_m: float = 0.640
    depth_m: float = 0.640
    base_height_m: float = 0.140
    max_lift_m: float = 1.400
    wheel_radius_m: float = 0.055
    rail_height_m: float = 0.280
    strut_radius_m: float = 0.018
    chassis_finish: str = "gunmetal_steel"
    strut_finish: str = "industrial_amber"
    deck_finish: str = "brushed_aluminum"

    def to_function_code(self) -> str:
        d = asdict(self)
        lines = ["scissor_lift({"]
        for k, v in d.items():
            val = f'"{v}"' if isinstance(v, str) else (f"{v:.3f}" if isinstance(v, float) else str(v))
            lines.append(f"  {k}: {val},")
        lines.append("})")
        return "\n".join(lines)


@dataclass
class WorkerRobotParams:
    family: str = "wheeled_bimanual"
    chassis_radius_m: float = 0.240
    torso_height_m: float = 0.560
    arm_dof: int = 3
    upper_arm_m: float = 0.360
    forearm_m: float = 0.320
    camera_fov_deg: float = 78.0
    payload_kg: float = 15.0
    body_finish: str = "ceramic_white"
    accent_finish: str = "cyan_emissive"

    def to_function_code(self) -> str:
        d = asdict(self)
        lines = ["worker_robot({"]
        for k, v in d.items():
            val = f'"{v}"' if isinstance(v, str) else (f"{v:.3f}" if isinstance(v, float) else str(v))
            lines.append(f"  {k}: {val},")
        lines.append("})")
        return "\n".join(lines)


@dataclass
class GantryCellParams:
    family: str = "cartesian_3axis"
    span_x_m: float = 3.500
    span_y_m: float = 1.900
    height_m: float = 2.600
    conveyor_rollers: int = 10
    beam_width_m: float = 0.140
    frame_finish: str = "safety_orange"
    rail_finish: str = "chrome_steel"

    def to_function_code(self) -> str:
        d = asdict(self)
        lines = ["gantry_cell({"]
        for k, v in d.items():
            val = f'"{v}"' if isinstance(v, str) else (f"{v:.3f}" if isinstance(v, float) else str(v))
            lines.append(f"  {k}: {val},")
        lines.append("})")
        return "\n".join(lines)


def generate_scissor_lift_mjcf_body(params: ScissorLiftParams | None = None) -> str:
    """Compile a detailed parametric Scissor Lift into MuJoCo MJCF body XML."""
    p = params or ScissorLiftParams()
    hw = p.width_m / 2.0
    hd = p.depth_m / 2.0
    wr = p.wheel_radius_m

    wheels = []
    for i, (wx, wy) in enumerate(
        [(-hw + 0.07, -hd + 0.07), (hw - 0.07, -hd + 0.07), (-hw + 0.07, hd - 0.07), (hw - 0.07, hd - 0.07)]
    ):
        wheels.append(
            f'      <geom name="lift_wheel_{i}" type="cylinder" pos="{wx:.3f} {wy:.3f} -0.025" '
            f'euler="1.5708 0 0" size="{wr:.3f} 0.028" mass="0.6" rgba="0.10 0.11 0.13 0.0"/>'
        )

    # X-shaped pantograph struts under the moving deck
    struts = []
    for side_idx, sy in enumerate((-hd * 0.65, hd * 0.65)):
        struts.append(
            f'        <geom name="lift_strut_a_{side_idx}" type="capsule" '
            f'fromto="-{hw*0.65:.3f} {sy:.3f} -0.35 {hw*0.65:.3f} {sy:.3f} 0.02" '
            f'size="{p.strut_radius_m:.3f}" mass="0.35" rgba="0.96 0.62 0.10 0.0"/>'
        )
        struts.append(
            f'        <geom name="lift_strut_b_{side_idx}" type="capsule" '
            f'fromto="{hw*0.65:.3f} {sy:.3f} -0.35 -{hw*0.65:.3f} {sy:.3f} 0.02" '
            f'size="{p.strut_radius_m:.3f}" mass="0.35" rgba="0.96 0.62 0.10 0.0"/>'
        )

    # Safety guardrail posts on deck corners
    rails = []
    for i, (rx, ry) in enumerate(
        [(-hw, -hd), (hw, -hd), (-hw, hd), (hw, hd)]
    ):
        rails.append(
            f'        <geom name="lift_post_{i}" type="cylinder" pos="{rx:.3f} {ry:.3f} {0.06 + p.rail_height_m/2:.3f}" '
            f'size="0.012 {p.rail_height_m/2:.3f}" mass="0.15" rgba="0.95 0.68 0.12 0.0"/>'
        )
    rails.append(
        f'        <geom name="lift_rail_back" type="capsule" '
        f'fromto="-{hw:.3f} {hd:.3f} {0.06 + p.rail_height_m:.3f} {hw:.3f} {hd:.3f} {0.06 + p.rail_height_m:.3f}" '
        f'size="0.014" mass="0.2" rgba="0.95 0.68 0.12 0.0"/>'
    )

    wheels_xml = "\n".join(wheels)
    struts_xml = "\n".join(struts)
    rails_xml = "\n".join(rails)

    return f"""    <!-- Parametric Asset: {p.family} Scissor Lift -->
    <body name="scissor_lift" pos="0.0 0.0 0.09">
      <joint name="j_lift_x" type="slide" axis="1 0 0" range="-2.0 2.4" damping="18.0"/>
      <joint name="j_lift_y" type="slide" axis="0 1 0" range="-1.1 1.1" damping="18.0"/>
      <joint name="j_lift_z" type="slide" axis="0 0 1" range="-0.1 6.2" damping="25.0"/>
      <geom name="lift_base" type="box" size="{hw:.3f} {hd:.3f} 0.045" mass="8.0" rgba="0.18 0.22 0.28 0.0"/>
      <geom name="lift_stripe" type="box" pos="0 -{hd+0.002:.3f} 0" size="{hw*0.85:.3f} 0.005 0.022" mass="0.1" rgba="0.96 0.64 0.10 0.0"/>
{wheels_xml}
      <body name="scissor_deck" pos="0 0 0.08">
        <joint name="j_scissor_ext" type="slide" axis="0 0 1" range="0.0 {p.max_lift_m:.3f}" damping="15.0"/>
        <geom name="lift_column" type="cylinder" pos="0 0 -0.02" size="0.065 0.06" mass="2.0" rgba="0.72 0.76 0.80 0.0"/>
{struts_xml}
        <geom name="lift_top" type="box" pos="0 0 0.05" size="{hw+0.02:.3f} {hd+0.02:.3f} 0.028" mass="3.0" rgba="0.82 0.86 0.90 0.0"/>
{rails_xml}
      </body>
    </body>"""


def get_scissor_lift_geom_names() -> tuple[str, ...]:
    """Return all geom names belonging to the parametric scissor lift."""
    return (
        "lift_base",
        "lift_stripe",
        "lift_wheel_0",
        "lift_wheel_1",
        "lift_wheel_2",
        "lift_wheel_3",
        "lift_column",
        "lift_strut_a_0",
        "lift_strut_b_0",
        "lift_strut_a_1",
        "lift_strut_b_1",
        "lift_top",
        "lift_post_0",
        "lift_post_1",
        "lift_post_2",
        "lift_post_3",
        "lift_rail_back",
    )


def export_parametric_manifest() -> dict[str, Any]:
    """Export all parametric asset specs for the interactive Code-as-World viewer."""
    return {
        "scissor_lift": asdict(ScissorLiftParams()),
        "worker_robot": asdict(WorkerRobotParams()),
        "gantry_cell": asdict(GantryCellParams()),
    }
