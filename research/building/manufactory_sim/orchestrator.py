"""3-Story Building Closed-Loop Physics Orchestrator.

Runs the full MuJoCo physics loop across:
  3F Living (Prompt & physical gap detection)
  -> 2F R&D (Hybrid Blueprint & MJCF generation + optional RL policy check)
  -> 1F Manufactory (Physical gantry assembly of Scissor Lift OR Unit-02 Robot)
  -> Freight Elevator (1F -> 3F vertical transport)
  -> 3F Execution (Dock on scissor lift, elevate, physically fix ceiling bulb)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from manufactory_sim.blueprints import Blueprint
from manufactory_sim.building_mjcf import build_three_story_mjcf
from manufactory_sim.procedural_assets import get_scissor_lift_geom_names
from manufactory_sim.render_utils import annotate_frame, save_video
from manufactory_sim.rnd_planner import RnDPlanner, RobotStateSnapshot


@dataclass
class SimulationResult:
    blueprint: Blueprint
    exported_mjcf_path: Path
    bulb_fixed: bool
    replicated_robot_active: bool
    min_bulb_distance_m: float
    used_rl_policy: bool
    video_path: Path | None = None


class BuildingOrchestrator:
    """Drives the 3-story MuJoCo building physics simulation end-to-end."""

    def __init__(
        self,
        planner: RnDPlanner | None = None,
        policy_path: Path | None = None,
    ) -> None:
        self.planner = planner or RnDPlanner()
        self.policy_path = policy_path
        self.xml = build_three_story_mjcf()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)

        # Resolve actuator IDs
        self.act = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in (
                "act_elevator_z",
                "act_gantry_x",
                "act_gantry_y",
                "act_gantry_z",
                "act_lift_x",
                "act_lift_y",
                "act_lift_z",
                "act_scissor_ext",
                "act_rep_x",
                "act_rep_y",
                "act_rep_arm",
                "act_rnd_yaw",
                "act_rnd_pitch",
                "act_home_x",
                "act_home_y",
                "act_home_z",
                "act_home_shoulder",
                "act_home_elbow",
            )
        }

        self.site_gantry_tcp = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "gantry_tcp")
        self.site_home_tcp = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "home_tcp")
        self.site_bulb = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "bulb_target")

        self.geom_bulb = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ceiling_bulb")
        self.geom_beacon = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "rnd_beacon")

        self.part_info = {}
        for pname, jname, gname in (
            ("part_chassis", "fj_part_chassis", "g_part_chassis"),
            ("part_scissor", "fj_part_scissor", "g_part_scissor"),
            ("part_platform", "fj_part_platform", "g_part_platform"),
        ):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            self.part_info[pname] = {
                "body": mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, pname),
                "qadr": self.model.jnt_qposadr[jid],
                "vadr": self.model.jnt_dofadr[jid],
                "geom": mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, gname),
            }

        self._attached_part: str | None = None
        self._frames: list[np.ndarray] = []
        self._renderer: mujoco.Renderer | None = None

    def _set_geoms_alpha(self, geom_names: tuple[str, ...], alpha: float) -> None:
        for gname in geom_names:
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, gname)
            self.model.geom_rgba[gid, 3] = alpha

    def _step_sim(
        self,
        n_steps: int,
        camera: str = "overview",
        title: str = "",
        subtitle: str = "",
        floor_badge: str = "ALL FLOORS",
        record: bool = False,
        frame_stride: int = 2,
    ) -> None:
        for i in range(n_steps):
            if self._attached_part is not None:
                p = self.part_info[self._attached_part]
                tcp = self.data.site_xpos[self.site_gantry_tcp]
                self.data.qpos[p["qadr"] : p["qadr"] + 3] = tcp - np.array([0.0, 0.0, 0.06])
                self.data.qvel[p["vadr"] : p["vadr"] + 6] = 0.0

            mujoco.mj_step(self.model, self.data)

            if record and (i % frame_stride == 0):
                assert self._renderer is not None
                self._renderer.update_scene(self.data, camera=camera)
                rgb = self._renderer.render()
                self._frames.append(annotate_frame(rgb, title, subtitle, floor_badge))

    def _move_gantry_world(
        self,
        wx: float,
        wy: float,
        wz: float,
        steps: int,
        record: bool,
        title: str,
        subtitle: str,
    ) -> None:
        # Gantry origin in world is (-0.45, 0.0, 2.40 - 0.10 - 0.12 - 0.15 = 2.03)
        gx = np.clip(wx + 0.45, -1.55, 1.55)
        gy = np.clip(wy, -0.65, 0.65)
        gz = np.clip(wz - 2.03, -1.85, 0.0)
        self.data.ctrl[self.act["act_gantry_x"]] = gx
        self.data.ctrl[self.act["act_gantry_y"]] = gy
        self.data.ctrl[self.act["act_gantry_z"]] = gz
        self._step_sim(
            steps,
            camera="cam_1f",
            title=title,
            subtitle=subtitle,
            floor_badge="1F MANUFACTORY",
            record=record,
        )

    def _run_factory_pick_and_place(
        self,
        part_name: str,
        place_xyz: tuple[float, float, float],
        record: bool,
        label: str,
    ) -> None:
        p = self.part_info[part_name]
        px, py, pz = self.data.xpos[p["body"]].copy()

        # 1. Hover above part
        self._move_gantry_world(px, py, 1.05, 55, record, f"1F Assembly: {label}", "Moving to raw bay")
        # 2. Descend & grasp
        self._move_gantry_world(px, py, pz + 0.08, 45, record, f"1F Assembly: {label}", "Picking module")
        self._attached_part = part_name
        # 3. Lift
        self._move_gantry_world(px, py, 1.10, 40, record, f"1F Assembly: {label}", "Lifting module")
        # 4. Carry over assembly pad
        tx, ty, tz = place_xyz
        self._move_gantry_world(tx, ty, 1.10, 60, record, f"1F Assembly: {label}", "Carrying to assembly pad")
        # 5. Place & release
        self._move_gantry_world(tx, ty, tz + 0.08, 45, record, f"1F Assembly: {label}", "Mounting module")
        self._attached_part = None
        self.data.qpos[p["qadr"] : p["qadr"] + 3] = [tx, ty, tz]
        self.data.qvel[p["vadr"] : p["vadr"] + 6] = 0.0
        # 6. Retract up
        self._move_gantry_world(tx, ty, 1.15, 30, record, f"1F Assembly: {label}", "Module locked")

    def run_mission(
        self,
        user_prompt: str,
        record_path: Path | None = None,
        blueprint_dir: Path = Path("outputs/blueprints"),
    ) -> SimulationResult:
        """Execute the full 3-floor physical mission for a given user prompt."""
        mujoco.mj_resetData(self.model, self.data)
        self._attached_part = None
        self._frames = []
        record = record_path is not None

        if record:
            self._renderer = mujoco.Renderer(self.model, height=544, width=960)

        # Reset visuals: broken bulb red, scissor lift & replica robot hidden until built
        self.model.geom_rgba[self.geom_bulb] = np.array([0.95, 0.18, 0.15, 1.0])
        self.model.geom_rgba[self.geom_beacon] = np.array([0.15, 0.45, 0.65, 1.0])
        self._set_geoms_alpha(get_scissor_lift_geom_names(), 0.0)
        self._set_geoms_alpha(("rep_base", "rep_torso", "rep_head", "rep_arm_geom"), 0.0)
        mujoco.mj_forward(self.model, self.data)

        print("\n" + "=" * 72)
        print(f"[3F LIVING] Incoming Prompt: {user_prompt}")
        print("=" * 72)

        # ---------------- PHASE 1: 3F PHYSICAL GAP EVALUATION ----------------
        # Home robot drives under ceiling bulb (-0.8, 0.0) and stretches straight up
        self.data.ctrl[self.act["act_home_x"]] = -0.80 - 0.20  # world x = -0.80
        self.data.ctrl[self.act["act_home_y"]] = 0.0 + 0.25    # world y = 0.0
        self.data.ctrl[self.act["act_home_z"]] = 0.0
        self.data.ctrl[self.act["act_home_shoulder"]] = 0.0
        self.data.ctrl[self.act["act_home_elbow"]] = 0.0
        self._step_sim(
            90,
            camera="cam_3f",
            title=f"Prompt: {user_prompt[:36]}",
            subtitle="3F Home Robot attempting reach check...",
            floor_badge="3F LIVING",
            record=record,
        )

        tcp_z = float(self.data.site_xpos[self.site_home_tcp][2])
        bulb_z = float(self.data.site_xpos[self.site_bulb][2])
        reach_above_floor = tcp_z - 6.0
        bulb_above_floor = bulb_z - 6.0
        initial_gap = float(
            np.linalg.norm(
                self.data.site_xpos[self.site_home_tcp] - self.data.site_xpos[self.site_bulb]
            )
        )
        print(
            f"[3F LIVING] Physical check: robot TCP reach={reach_above_floor:.2f}m, "
            f"bulb height={bulb_above_floor:.2f}m -> gap={initial_gap:.2f}m (OUT OF REACH!)"
        )

        # ---------------- PHASE 2: 2F R&D BLUEPRINT & MJCF GENERATION ----------------
        self.model.geom_rgba[self.geom_beacon] = np.array([0.10, 0.95, 1.0, 1.0])
        state = RobotStateSnapshot(
            max_reach_height_m=reach_above_floor,
            target_height_m=bulb_above_floor,
            active_factory_robots=1,
        )
        blueprint = self.planner.plan(user_prompt, state)

        blueprint_dir.mkdir(parents=True, exist_ok=True)
        mjcf_out = blueprint_dir / f"{blueprint.blueprint_id}.xml"
        mjcf_out.write_text(blueprint.export_standalone_mjcf(), encoding="utf-8")

        print(f"[2F R&D] Planner mode : {'LLM API' if self.planner.llm_enabled else 'Built-in Hybrid'}")
        print(f"[2F R&D] Gap Analysis : {blueprint.gap_analysis}")
        print(f"[2F R&D] Blueprint    : {blueprint.product_name} ({blueprint.product_type})")
        print(f"[2F R&D] BOM Modules  : {', '.join(blueprint.modules)} ({blueprint.total_mass_kg():.1f} kg)")
        print(f"[2F R&D] Exported MJCF: {mjcf_out}")

        # Animate 2F R&D test arm validating the blueprint
        for step_k in range(3):
            self.data.ctrl[self.act["act_rnd_yaw"]] = 0.9 * math.sin(step_k * 1.4)
            self.data.ctrl[self.act["act_rnd_pitch"]] = 0.6 * math.cos(step_k * 1.2)
            self._step_sim(
                35,
                camera="cam_2f",
                title=f"2F R&D Designing: {blueprint.product_name}",
                subtitle=f"BOM: {' + '.join(blueprint.modules[:3])}",
                floor_badge="2F R&D LAB",
                record=record,
            )

        # ---------------- PHASE 3: 1F MANUFACTORY ASSEMBLY ----------------
        print("[1F FACTORY] Executing standardized modular assembly SOP...")
        self._run_factory_pick_and_place("part_chassis", (0.0, 0.0, 0.13), record, "Chassis")
        self._run_factory_pick_and_place("part_scissor", (0.0, 0.0, 0.25), record, "Core Module")
        self._run_factory_pick_and_place("part_platform", (0.0, 0.0, 0.36), record, "Top Deck")

        # Hide raw stacked parts and activate the unified actuated assembly
        for p in self.part_info.values():
            self.model.geom_rgba[p["geom"], 3] = 0.0

        bulb_fixed = False
        replicated_active = False
        min_bulb_dist = initial_gap
        used_rl_policy = False

        if blueprint.product_type == "worker_robot":
            # -------- SCENARIO B: ROBOT BUILDS ROBOT ON 1F --------
            print("[1F FACTORY] Activating newly manufactured Worker Robot (Unit-02)!")
            self._set_geoms_alpha(("rep_base", "rep_torso", "rep_head", "rep_arm_geom"), 1.0)
            replicated_active = True

            # Drive Unit-02 from assembly bay onto active factory floor & wave arm
            for wx, wy, arm in ((0.65, -0.55, 0.7), (1.15, -0.85, -0.5), (0.85, -0.35, 0.4)):
                self.data.ctrl[self.act["act_rep_x"]] = wx
                self.data.ctrl[self.act["act_rep_y"]] = wy
                self.data.ctrl[self.act["act_rep_arm"]] = arm
                self._step_sim(
                    55,
                    camera="cam_1f",
                    title="ROBOT BUILDS ROBOT: Unit-02 Online!",
                    subtitle="1F capacity doubled (2 autonomous factory robots active)",
                    floor_badge="1F MANUFACTORY",
                    record=record,
                )
            # Final overview shot
            self._step_sim(
                50,
                camera="overview",
                title="Manufactory Replication Complete",
                subtitle="Unit-02 joins 1F assembly line",
                floor_badge="ALL FLOORS",
                record=record,
            )
        else:
            # -------- SCENARIO A: SCISSOR LIFT -> ELEVATOR -> 3F BULB REPAIR --------
            print("[1F FACTORY] Autonomous Scissor Lift assembled! Loading freight elevator...")
            self._set_geoms_alpha(get_scissor_lift_geom_names(), 1.0)

            # Roll scissor lift from assembly pad (x=0.0) into freight elevator (x=2.05)
            self.data.ctrl[self.act["act_lift_x"]] = 2.05
            self.data.ctrl[self.act["act_lift_y"]] = 0.0
            self.data.ctrl[self.act["act_lift_z"]] = 0.0
            self._step_sim(
                75,
                camera="overview",
                title="1F -> 3F Freight Elevator Dispatch",
                subtitle="Scissor Lift boarding elevator at 1F",
                floor_badge="ELEVATOR",
                record=record,
            )

            # Elevate both elevator car and scissor lift from 1F (0.0) -> 3F (6.0)
            for z_step in np.linspace(0.0, 6.0, 12):
                self.data.ctrl[self.act["act_elevator_z"]] = float(z_step)
                self.data.ctrl[self.act["act_lift_z"]] = float(z_step)
                self._step_sim(
                    16,
                    camera="overview",
                    title="Vertical Transport: 1F -> 2F -> 3F",
                    subtitle=f"Elevator height z = {z_step:.1f}m",
                    floor_badge="ELEVATOR",
                    record=record,
                )

            # Move Home Robot aside briefly, roll Scissor Lift under the ceiling bulb (-0.8, 0.0)
            self.data.ctrl[self.act["act_home_x"]] = 0.35
            self.data.ctrl[self.act["act_home_y"]] = -0.35
            self.data.ctrl[self.act["act_lift_x"]] = -0.80
            self.data.ctrl[self.act["act_lift_y"]] = 0.0
            self._step_sim(
                85,
                camera="cam_3f",
                title="Scissor Lift Arrived on 3F",
                subtitle="Positioning directly beneath broken ceiling bulb",
                floor_badge="3F LIVING",
                record=record,
            )

            # Home Robot steps up onto Scissor Lift platform cleanly (avoid side bump)
            self.data.ctrl[self.act["act_home_z"]] = 0.48
            self._step_sim(
                45,
                camera="cam_3f",
                title="3F Home Robot Docking",
                subtitle="Clearing scissor lift deck height",
                floor_badge="3F LIVING",
                record=record,
            )
            self.data.ctrl[self.act["act_home_x"]] = -0.80 - 0.20
            self.data.ctrl[self.act["act_home_y"]] = 0.0 + 0.25
            self._step_sim(
                55,
                camera="cam_3f",
                title="3F Home Robot Docking",
                subtitle="Aligning above scissor lift deck",
                floor_badge="3F LIVING",
                record=record,
            )
            self.data.ctrl[self.act["act_home_z"]] = 0.34
            self._step_sim(
                30,
                camera="cam_3f",
                title="3F Home Robot Docking",
                subtitle="Docked cleanly onto manufactured scissor lift platform",
                floor_badge="3F LIVING",
                record=record,
            )

            # Optional: run trained PPO policy if provided!
            if self.policy_path is not None and self.policy_path.exists():
                used_rl_policy = True
                print(f"[3F LIVING] Executing trained PPO RL policy: {self.policy_path}")
                from stable_baselines3 import PPO

                model_rl = PPO.load(str(self.policy_path))
                for _ in range(70):
                    tcp = self.data.site_xpos[self.site_home_tcp]
                    bulb = self.data.site_xpos[self.site_bulb]
                    obs = np.concatenate(
                        [
                            tcp,
                            bulb,
                            bulb - tcp,
                            [
                                self.data.ctrl[self.act["act_home_x"]],
                                self.data.ctrl[self.act["act_home_y"]],
                                self.data.ctrl[self.act["act_scissor_ext"]],
                                self.data.ctrl[self.act["act_home_shoulder"]],
                                self.data.ctrl[self.act["act_home_elbow"]],
                            ],
                        ]
                    ).astype(np.float32)
                    act_vec, _ = model_rl.predict(obs, deterministic=True)
                    tx = -0.35 + float(act_vec[0]) * 1.15
                    ty = float(act_vec[1]) * 0.65
                    ext = (float(act_vec[2]) + 1.0) * 0.70
                    self.data.ctrl[self.act["act_lift_x"]] = tx
                    self.data.ctrl[self.act["act_lift_y"]] = ty
                    self.data.ctrl[self.act["act_scissor_ext"]] = ext
                    self.data.ctrl[self.act["act_home_x"]] = tx - 0.20
                    self.data.ctrl[self.act["act_home_y"]] = ty + 0.25
                    self.data.ctrl[self.act["act_home_z"]] = 0.34 + ext
                    self.data.ctrl[self.act["act_home_shoulder"]] = float(act_vec[3]) * 1.2
                    self.data.ctrl[self.act["act_home_elbow"]] = float(act_vec[4]) * 1.2
                    self._step_sim(
                        8,
                        camera="cam_3f",
                        title="3F PPO RL Policy Active",
                        subtitle="Elevating scissor lift & reaching ceiling bulb",
                        floor_badge="3F LIVING",
                        record=record,
                        frame_stride=2,
                    )
                    dist = float(
                        np.linalg.norm(
                            self.data.site_xpos[self.site_home_tcp]
                            - self.data.site_xpos[self.site_bulb]
                        )
                    )
                    min_bulb_dist = min(min_bulb_dist, dist)
                    if dist < 0.18:
                        bulb_fixed = True
                        break
            else:
                # Smooth closed-loop scissor elevation + bulb contact
                for ext in np.linspace(0.0, 0.85, 16):
                    self.data.ctrl[self.act["act_scissor_ext"]] = float(ext)
                    self.data.ctrl[self.act["act_home_z"]] = 0.34 + float(ext)
                    self.data.ctrl[self.act["act_home_shoulder"]] = 0.0
                    self.data.ctrl[self.act["act_home_elbow"]] = 0.0
                    self._step_sim(
                        20,
                        camera="cam_3f",
                        title="Scissor Lift Elevating!",
                        subtitle=f"Platform height +{ext:.2f}m -> approaching ceiling bulb",
                        floor_badge="3F LIVING",
                        record=record,
                    )
                    dist = float(
                        np.linalg.norm(
                            self.data.site_xpos[self.site_home_tcp]
                            - self.data.site_xpos[self.site_bulb]
                        )
                    )
                    min_bulb_dist = min(min_bulb_dist, dist)
                    if dist < 0.18:
                        bulb_fixed = True
                        break

            if bulb_fixed:
                self.model.geom_rgba[self.geom_bulb] = np.array([1.0, 0.94, 0.32, 1.0])
                print(
                    f"[3F LIVING] SUCCESS! Bulb physically contacted (dist={min_bulb_dist:.3f}m) "
                    "and repaired! Light is ON."
                )
                self._step_sim(
                    60,
                    camera="cam_3f",
                    title="MISSION COMPLETE: Ceiling Bulb Repaired!",
                    subtitle="3F Home Robot fixed bulb using 1F-manufactured Scissor Lift",
                    floor_badge="3F LIVING",
                    record=record,
                )
                self._step_sim(
                    55,
                    camera="overview",
                    title="Full 3-Story Closed Loop Complete",
                    subtitle="3F Prompt -> 2F R&D -> 1F Manufactory -> 3F Delivery",
                    floor_badge="ALL FLOORS",
                    record=record,
                )

        saved_video: Path | None = None
        if record and record_path is not None:
            saved_video = save_video(self._frames, record_path, fps=24)
            print(f"[RENDER] Saved simulation video to: {saved_video}")
            if self._renderer is not None:
                self._renderer.close()
                self._renderer = None

        return SimulationResult(
            blueprint=blueprint,
            exported_mjcf_path=mjcf_out,
            bulb_fixed=bulb_fixed,
            replicated_robot_active=replicated_active,
            min_bulb_distance_m=min_bulb_dist,
            used_rl_policy=used_rl_policy,
            video_path=saved_video,
        )
