"""Modular hardware catalog, BOM blueprints, and MJCF XML component generators.

The core philosophy of the 2F R&D & 1F Manufactory pipeline:
- Standardized mechanical/electrical interfaces (modules) enable deterministic
  factory assembly AND robot-builds-robot replication.
- Open-ended user prompts from 3F are translated into structured Blueprints
  composed of these physical modules, which compile directly into MuJoCo MJCF.
"""

from __future__ import annotations

from dataclasses import dataclass, field, asdict
from typing import Any


@dataclass
class ModuleSpec:
    """A standardized physical hardware module stocked on 1F."""

    module_id: str
    name: str
    mass_kg: float
    size_xyz: tuple[float, float, float]  # half-sizes in meters for box geom
    rgba: tuple[float, float, float, float]
    role: str
    provides_capabilities: list[str] = field(default_factory=list)


# Standardized parts library stocked at 1F raw-materials bay
MODULE_CATALOG: dict[str, ModuleSpec] = {
    "chassis_base": ModuleSpec(
        module_id="chassis_base",
        name="Omnidirectional Mobile Chassis",
        mass_kg=12.0,
        size_xyz=(0.24, 0.24, 0.06),
        rgba=(0.22, 0.28, 0.36, 1.0),
        role="mobility",
        provides_capabilities=["mobile_base", "payload_carry"],
    ),
    "scissor_mechanism": ModuleSpec(
        module_id="scissor_mechanism",
        name="Actuated Scissor Lift Column",
        mass_kg=8.5,
        size_xyz=(0.20, 0.20, 0.10),
        rgba=(0.95, 0.62, 0.12, 1.0),
        role="elevation",
        provides_capabilities=["vertical_lift_1.6m", "high_reach"],
    ),
    "top_platform": ModuleSpec(
        module_id="top_platform",
        name="Anti-Slip Working Platform",
        mass_kg=4.0,
        size_xyz=(0.26, 0.26, 0.03),
        rgba=(0.82, 0.85, 0.88, 1.0),
        role="support",
        provides_capabilities=["robot_docking_pad"],
    ),
    "arm_unit": ModuleSpec(
        module_id="arm_unit",
        name="3-DOF Modular Manipulator Arm",
        mass_kg=5.0,
        size_xyz=(0.08, 0.08, 0.22),
        rgba=(0.18, 0.68, 0.86, 1.0),
        role="manipulation",
        provides_capabilities=["grasp", "screw_bulb", "assemble_parts"],
    ),
    "compute_core": ModuleSpec(
        module_id="compute_core",
        name="AI Compute & Vision Head",
        mass_kg=2.5,
        size_xyz=(0.10, 0.10, 0.08),
        rgba=(0.15, 0.85, 0.55, 1.0),
        role="intelligence",
        provides_capabilities=["autonomous_control", "vision_perception"],
    ),
    "gripper_extender": ModuleSpec(
        module_id="gripper_extender",
        name="Precision Gripper & Torque Tool",
        mass_kg=1.5,
        size_xyz=(0.07, 0.07, 0.12),
        rgba=(0.85, 0.28, 0.32, 1.0),
        role="end_effector",
        provides_capabilities=["fine_manipulation", "screw_bulb", "fold_cloth"],
    ),
}


@dataclass
class Blueprint:
    """Manufacturing blueprint designed by 2F R&D and executed by 1F Manufactory."""

    blueprint_id: str
    product_name: str
    product_type: str  # "scissor_lift" | "worker_robot" | "custom_tool"
    target_floor: int  # 1 (Factory replication) or 3 (Home delivery)
    user_prompt: str
    gap_analysis: str
    modules: list[str]
    assembly_steps: list[str]
    estimated_reach_m: float = 0.0
    requires_rl_finetune: bool = False
    rl_task_name: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def total_mass_kg(self) -> float:
        return sum(MODULE_CATALOG[m].mass_kg for m in self.modules if m in MODULE_CATALOG)

    def export_standalone_mjcf(self) -> str:
        """Export this blueprint as a standalone MuJoCo MJCF XML for 2F R&D validation or RL."""
        bodies_xml: list[str] = []
        actuators_xml: list[str] = []
        z_cursor = 0.08

        for idx, mod_id in enumerate(self.modules):
            spec = MODULE_CATALOG.get(mod_id)
            if spec is None:
                continue
            sx, sy, sz = spec.size_xyz
            r, g, b, a = spec.rgba
            joint_xml = ""
            if mod_id == "scissor_mechanism":
                joint_xml = (
                    f'<joint name="j_{mod_id}_{idx}" type="slide" axis="0 0 1" '
                    f'range="0 1.45" damping="8.0"/>'
                )
                actuators_xml.append(
                    f'    <position name="act_{mod_id}_{idx}" joint="j_{mod_id}_{idx}" '
                    f'kp="600" kv="80" ctrlrange="0 1.45"/>'
                )
            elif mod_id == "arm_unit":
                joint_xml = (
                    f'<joint name="j_{mod_id}_{idx}" type="hinge" axis="0 1 0" '
                    f'range="-1.2 1.2" damping="2.0"/>'
                )
                actuators_xml.append(
                    f'    <position name="act_{mod_id}_{idx}" joint="j_{mod_id}_{idx}" '
                    f'kp="180" kv="25" ctrlrange="-1.2 1.2"/>'
                )

            bodies_xml.append(
                f'    <body name="part_{idx}_{mod_id}" pos="0 0 {z_cursor:.3f}">\n'
                f"      {joint_xml}\n"
                f'      <geom type="box" size="{sx:.3f} {sy:.3f} {sz:.3f}" '
                f'mass="{spec.mass_kg:.2f}" rgba="{r:.2f} {g:.2f} {b:.2f} {a:.2f}"/>\n'
                f"    </body>"
            )
            z_cursor += sz * 2.0 + 0.02

        act_block = "\n".join(actuators_xml)
        body_block = "\n".join(bodies_xml)
        return f"""<mujoco model="{self.blueprint_id}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.005" gravity="0 0 -9.81"/>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.85 0.87 0.9 1"/>
{body_block}
  </worldbody>
  <actuator>
{act_block}
  </actuator>
</mujoco>
"""
