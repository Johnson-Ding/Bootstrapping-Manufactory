"""Offline modular planner for the scripted building example."""
from __future__ import annotations

from dataclasses import dataclass

from manufactory_sim.blueprints import Blueprint, MODULE_CATALOG


@dataclass
class RobotStateSnapshot:
    """Physical capability snapshot reported by 3F Home Robot or 1F Factory."""

    max_reach_height_m: float = 1.15
    target_height_m: float = 2.42
    active_factory_robots: int = 1
    pending_orders: int = 0
    installed_capabilities: tuple[str, ...] = ("mobile_base", "grasp", "screw_bulb")


class RnDPlanner:
    llm_enabled = False

    def plan(self, user_prompt: str, state: RobotStateSnapshot) -> Blueprint:
        text = user_prompt.lower()

        # Scenario B: Robot builds robot (factory replication / capacity expansion)
        if any(
            kw in text
            for kw in (
                "造机器人",
                "复制",
                "新机器人",
                "扩容",
                "产能",
                "replicate",
                "build robot",
                "new robot",
                "worker robot",
            )
        ):
            return Blueprint(
                blueprint_id="bp_worker_robot_v1",
                product_name="Autonomous Factory Worker Robot (Unit-02)",
                product_type="worker_robot",
                target_floor=1,
                user_prompt=user_prompt,
                gap_analysis=(
                    f"1F currently has {state.active_factory_robots} assembly robot(s). "
                    "To scale parallel manufacturing throughput, 1F must replicate a new "
                    "standardized worker robot from modular stock."
                ),
                modules=["chassis_base", "arm_unit", "compute_core", "gripper_extender"],
                assembly_steps=[
                    "Pick Omnidirectional Mobile Chassis from 1F raw bay -> Assembly Pad",
                    "Mount 3-DOF Modular Manipulator Arm onto chassis standardized flange",
                    "Install AI Compute & Vision Head + Precision Gripper",
                    "Run 2F RL policy checkpoint verification & activate Unit-02 on 1F",
                ],
                estimated_reach_m=1.20,
                requires_rl_finetune=True,
                rl_task_name="factory_assembly",
            )

        # Scenario A: Fix ceiling light bulb / high reach task -> Auto Scissor Lift
        if any(
            kw in text
            for kw in (
                "灯泡",
                "换灯",
                "修灯",
                "天花板",
                "高处",
                "升降梯",
                "梯子",
                "bulb",
                "ceiling",
                "light",
                "lift",
            )
        ):
            height_gap = max(0.0, state.target_height_m - state.max_reach_height_m)
            return Blueprint(
                blueprint_id="bp_auto_scissor_lift_v1",
                product_name="Autonomous Mobile Scissor Lift",
                product_type="scissor_lift",
                target_floor=3,
                user_prompt=user_prompt,
                gap_analysis=(
                    f"3F Home Robot max reach is {state.max_reach_height_m:.2f}m, "
                    f"but ceiling bulb is at {state.target_height_m:.2f}m "
                    f"(vertical gap: {height_gap:.2f}m). "
                    "Designing an actuated mobile scissor lift (+1.45m elevation)."
                ),
                modules=["chassis_base", "scissor_mechanism", "top_platform"],
                assembly_steps=[
                    "Pick Omnidirectional Mobile Chassis from 1F raw bay -> Assembly Pad",
                    "Bolt Actuated Scissor Lift Column onto chassis",
                    "Mount Anti-Slip Working Platform on top of scissor column",
                    "Load finished Scissor Lift into vertical freight elevator -> 3F Living",
                ],
                estimated_reach_m=state.max_reach_height_m + 1.45,
                requires_rl_finetune=True,
                rl_task_name="home_bulb_fix",
            )

        # Fallback: General open-ended custom tool blueprint
        return Blueprint(
            blueprint_id="bp_custom_service_rig_v1",
            product_name="Modular Home Service Rig",
            product_type="scissor_lift",
            target_floor=3,
            user_prompt=user_prompt,
            gap_analysis=(
                f"Open-ended request '{user_prompt}' requires extended reach and fine "
                "manipulation beyond base home robot configuration. Composing modular "
                "elevation + precision tool rig."
            ),
            modules=["chassis_base", "scissor_mechanism", "top_platform", "gripper_extender"],
            assembly_steps=[
                "Stage Mobile Chassis at 1F Assembly Pad",
                "Attach Actuated Scissor Lift Column & Working Platform",
                "Mount Precision Gripper & Torque Tool attachment",
                "Deliver via freight elevator to 3F Living Room",
            ],
            estimated_reach_m=state.max_reach_height_m + 1.45,
            requires_rl_finetune=True,
            rl_task_name="home_bulb_fix",
        )
