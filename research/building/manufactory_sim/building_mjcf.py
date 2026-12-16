"""High-Detail 3-Story Vertical Building MuJoCo MJCF Scene Compiler.

Built on the 'Every Asset Is a Function' (Code as World) philosophy:
- 1F (z = 0.0m): High-detail Manufactory with roller conveyor, safety stripes,
  3-axis overhead gantry, parametric X-pantograph scissor lift, Unit-02 replica.
- 2F (z = 3.0m): R&D Studio with holographic CAD table, glass balustrade,
  dual-monitor console, and articulated RL validation arm.
- 3F (z = 6.0m): Warm Scandinavian Living Room with wood flooring, sofa with
  cushions, coffee table, bookshelf, designer ceiling chandelier + bulb, and
  an articulated Home Robot equipped with a real first-person egocentric camera!
"""

from __future__ import annotations

from manufactory_sim.procedural_assets import generate_scissor_lift_mjcf_body


FLOOR_1_Z = 0.0
FLOOR_2_Z = 3.0
FLOOR_3_Z = 6.0
BULB_WORLD_POS = (-0.8, 0.0, 8.42)


def _generate_conveyor_rollers_xml() -> str:
    rollers = []
    for i in range(7):
        rx = 0.62 + i * 0.11
        rollers.append(
            f'    <geom name="roller_{i}" type="cylinder" pos="{rx:.2f} 0.0 0.065" '
            f'euler="1.5708 0 0" size="0.022 0.34" rgba="0.58 0.62 0.68 1"/>'
        )
    return "\n".join(rollers)


def build_three_story_mjcf() -> str:
    """Return the high-detail parametric MuJoCo MJCF XML for Manufactoryville."""
    scissor_xml = generate_scissor_lift_mjcf_body()
    rollers_xml = _generate_conveyor_rollers_xml()

    return f"""<mujoco model="three_story_manufactory">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.005" gravity="0 0 -9.81" integrator="implicitfast"/>

  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.72 0.74 0.78" ambient="0.40 0.42 0.46" specular="0.35 0.35 0.35"/>
    <rgba haze="0.06 0.08 0.11 1"/>
  </visual>

  <asset>
    <texture name="grid_tex" type="2d" builtin="checker" width="512" height="512"
             rgb1="0.14 0.17 0.21" rgb2="0.18 0.21 0.26"/>
    <texture name="wood_tex" type="2d" builtin="checker" width="512" height="512"
             rgb1="0.72 0.57 0.42" rgb2="0.66 0.51 0.37"/>
    <texture name="rnd_tex" type="2d" builtin="checker" width="512" height="512"
             rgb1="0.14 0.21 0.29" rgb2="0.17 0.25 0.34"/>
    <material name="factory_floor_mat" texture="grid_tex" texrepeat="10 6" reflectance="0.18" shininess="0.4"/>
    <material name="rnd_floor_mat" texture="rnd_tex" texrepeat="8 6" reflectance="0.22" shininess="0.5"/>
    <material name="home_floor_mat" texture="wood_tex" texrepeat="12 6" reflectance="0.12" shininess="0.25"/>
    <material name="pillar_mat" rgba="0.22 0.25 0.30 1" specular="0.5" shininess="0.6"/>
    <material name="glass_mat" rgba="0.55 0.80 0.96 0.22" specular="0.8" shininess="0.9"/>
    <material name="brass_mat" rgba="0.84 0.68 0.34 1" specular="0.8" shininess="0.8"/>
  </asset>

  <worldbody>
    <!-- Studio Multi-Floor Lighting -->
    <light name="sun_main" pos="4 -7 12" dir="-0.25 0.45 -0.75" diffuse="0.85 0.86 0.88" castshadow="true"/>
    <light name="fill_1f" pos="-0.2 -3.2 2.2" dir="0.05 0.8 -0.35" diffuse="0.78 0.82 0.90" castshadow="false"/>
    <light name="fill_2f" pos="-0.2 -3.2 5.1" dir="0.05 0.8 -0.35" diffuse="0.72 0.86 0.96" castshadow="false"/>
    <light name="fill_3f" pos="-0.3 -3.4 7.7" dir="0.08 0.85 -0.20" diffuse="1.05 0.98 0.86" castshadow="false"/>
    <light name="fill_3f_warm" pos="-1.2 -1.2 8.2" dir="0.2 0.3 -0.8" diffuse="0.65 0.60 0.50" castshadow="false"/>

    <!-- Multi-View Studio Cameras -->
    <camera name="overview" pos="0.15 -9.8 5.0" xyaxes="1 0 0 0 0.14 0.99" fovy="52"/>
    <camera name="cam_1f" pos="0.15 -5.0 1.9" xyaxes="1 0 0 0 0.24 0.97" fovy="45"/>
    <camera name="cam_2f" pos="0.10 -4.6 4.7" xyaxes="1 0 0 0 0.22 0.97" fovy="45"/>
    <camera name="cam_3f" pos="-0.15 -4.9 7.6" xyaxes="1 0 0 0 0.16 0.99" fovy="46"/>

    <!-- Ground plane -->
    <geom name="ground" type="plane" size="18 18 0.1" rgba="0.07 0.09 0.12 1"/>

    <!-- ==================== ARCHITECTURAL BUILDING SHELL ==================== -->
    <geom name="col_fl" type="box" pos="-2.65 -1.65 4.5" size="0.08 0.08 4.5" material="pillar_mat"/>
    <geom name="col_fr" type="box" pos=" 2.65 -1.65 4.5" size="0.08 0.08 4.5" material="pillar_mat"/>
    <geom name="col_bl" type="box" pos="-2.65  1.65 4.5" size="0.08 0.08 4.5" material="pillar_mat"/>
    <geom name="col_br" type="box" pos=" 2.65  1.65 4.5" size="0.08 0.08 4.5" material="pillar_mat"/>

    <!-- Back walls with architectural wainscot / panels -->
    <geom name="wall_1f" type="box" pos="0 1.68 1.45" size="2.65 0.05 1.45" rgba="0.13 0.16 0.20 1"/>
    <geom name="wall_1f_stripe" type="box" pos="0 1.62 0.18" size="2.55 0.01 0.06" rgba="0.92 0.62 0.10 1"/>
    <geom name="wall_2f" type="box" pos="0 1.68 4.45" size="2.65 0.05 1.45" rgba="0.10 0.16 0.24 1"/>
    <geom name="wall_2f_screen" type="box" pos="-0.6 1.61 4.65" size="1.10 0.02 0.52" rgba="0.06 0.45 0.65 1"/>
    <geom name="wall_3f" type="box" pos="0 1.68 7.45" size="2.65 0.05 1.45" rgba="0.91 0.88 0.82 1"/>
    <geom name="wall_3f_window" type="box" pos="-0.8 1.62 7.55" size="1.15 0.02 0.68" rgba="0.62 0.80 0.94 0.92"/>
    <geom name="wall_3f_mullion_v" type="box" pos="-0.8 1.60 7.55" size="0.03 0.03 0.68" rgba="0.22 0.24 0.28 1"/>
    <geom name="wall_3f_mullion_h" type="box" pos="-0.8 1.60 7.55" size="1.15 0.03 0.03" rgba="0.22 0.24 0.28 1"/>

    <!-- Floor Slabs -->
    <geom name="slab_1f" type="box" pos="0.0 0.0 -0.05" size="2.70 1.70 0.05" material="factory_floor_mat"/>
    <geom name="slab_2f" type="box" pos="-0.55 0.0 2.95" size="2.12 1.70 0.05" material="rnd_floor_mat"/>
    <geom name="slab_3f" type="box" pos="-0.55 0.0 5.95" size="2.12 1.70 0.05" material="home_floor_mat"/>
    <geom name="slab_roof" type="box" pos="0.0 0.0 8.95" size="2.70 1.70 0.06" rgba="0.20 0.23 0.28 1"/>

    <!-- Architectural Glass Balustrades on 2F & 3F front edge -->
    <geom name="glass_rail_2f" type="box" pos="-0.55 -1.60 3.35" size="2.02 0.015 0.35" material="glass_mat"/>
    <geom name="handrail_2f" type="capsule" fromto="-2.55 -1.60 3.72 1.48 -1.60 3.72" size="0.02" material="brass_mat"/>
    <geom name="glass_rail_3f" type="box" pos="-0.55 -1.60 6.35" size="2.02 0.015 0.35" material="glass_mat"/>
    <geom name="handrail_3f" type="capsule" fromto="-2.55 -1.60 6.72 1.48 -1.60 6.72" size="0.02" material="brass_mat"/>

    <!-- Elevator Shaft Guide Rails & Glass Enclosure -->
    <geom name="shaft_rail_l" type="cylinder" pos="1.65  0.55 4.5" size="0.028 4.4" material="brass_mat"/>
    <geom name="shaft_rail_r" type="cylinder" pos="2.45  0.55 4.5" size="0.028 4.4" material="brass_mat"/>
    <geom name="shaft_rail_fl" type="cylinder" pos="1.65 -0.55 4.5" size="0.028 4.4" material="brass_mat"/>
    <geom name="shaft_rail_fr" type="cylinder" pos="2.45 -0.55 4.5" size="0.028 4.4" material="brass_mat"/>
    <geom name="shaft_glass" type="box" pos="2.05 -0.58 4.5" size="0.42 0.01 4.4" material="glass_mat"/>

    <!-- ==================== VERTICAL FREIGHT ELEVATOR ==================== -->
    <body name="elevator_car" pos="2.05 0.0 0.04">
      <joint name="j_elevator_z" type="slide" axis="0 0 1" range="0.0 6.0" damping="30.0"/>
      <geom name="elevator_deck" type="box" size="0.46 0.56 0.04" mass="25.0" rgba="0.90 0.66 0.14 1"/>
      <geom name="elevator_back" type="box" pos="0 0.52 0.45" size="0.44 0.02 0.42" mass="2.0" rgba="0.28 0.32 0.38 0.85"/>
    </body>

    <!-- ==================== 1F: MANUFACTORY ASSEMBLY LINE ==================== -->
    <geom name="raw_table" type="box" pos="-1.75 0.0 0.18" size="0.48 0.72 0.18" rgba="0.22 0.26 0.34 1"/>
    <geom name="assembly_pad" type="box" pos="0.0 0.0 0.04" size="0.62 0.62 0.04" rgba="0.14 0.48 0.36 1"/>
    <geom name="assembly_ring" type="cylinder" pos="0.0 0.0 0.082" size="0.46 0.004" rgba="0.18 0.88 0.62 1"/>
    <geom name="conveyor_belt" type="box" pos="0.95 0.0 0.03" size="0.44 0.38 0.03" rgba="0.14 0.16 0.20 1"/>
{rollers_xml}

    <!-- 1F Gantry Assembly Robot -->
    <geom name="gantry_frame_l" type="box" pos="-2.15 0.95 1.30" size="0.065 0.065 1.30" rgba="0.90 0.46 0.10 1"/>
    <geom name="gantry_frame_r" type="box" pos=" 1.25 0.95 1.30" size="0.065 0.065 1.30" rgba="0.90 0.46 0.10 1"/>
    <geom name="gantry_beam" type="box" pos="-0.45 0.95 2.55" size="1.78 0.075 0.075" rgba="0.95 0.52 0.12 1"/>

    <body name="factory_gantry_x" pos="-0.45 0.0 2.40">
      <joint name="j_gantry_x" type="slide" axis="1 0 0" range="-1.55 1.55" damping="12.0"/>
      <geom name="gantry_carriage" type="box" size="0.12 0.98 0.06" mass="6.0" rgba="0.96 0.58 0.14 1"/>
      <body name="factory_gantry_y" pos="0 0 -0.10">
        <joint name="j_gantry_y" type="slide" axis="0 1 0" range="-0.65 0.65" damping="10.0"/>
        <geom name="gantry_head" type="box" size="0.11 0.11 0.08" mass="3.0" rgba="0.20 0.24 0.30 1"/>
        <body name="factory_gantry_z" pos="0 0 -0.12">
          <joint name="j_gantry_z" type="slide" axis="0 0 1" range="-1.85 0.0" damping="10.0"/>
          <geom name="gantry_shaft" type="cylinder" pos="0 0 0.45" size="0.036 0.55" mass="1.5" rgba="0.76 0.80 0.84 1"/>
          <geom name="gantry_claw" type="box" pos="0 0 -0.10" size="0.14 0.14 0.04" mass="1.0" rgba="0.12 0.82 0.92 1"/>
          <camera name="ego_factory_cam" pos="0 -0.22 -0.05" xyaxes="1 0 0 0 0.45 0.89" fovy="70"/>
          <site name="gantry_tcp" pos="0 0 -0.15" size="0.04" rgba="0 1 1 1"/>
        </body>
      </body>
    </body>

    <!-- 1F Modular Parts on Raw Table -->
    <body name="part_chassis" pos="-1.75 -0.36 0.42">
      <freejoint name="fj_part_chassis"/>
      <geom name="g_part_chassis" type="box" size="0.22 0.22 0.05" mass="3.0" rgba="0.22 0.30 0.40 1"/>
    </body>
    <body name="part_scissor" pos="-1.75 0.05 0.44">
      <freejoint name="fj_part_scissor"/>
      <geom name="g_part_scissor" type="box" size="0.18 0.18 0.07" mass="2.0" rgba="0.95 0.62 0.12 1"/>
    </body>
    <body name="part_platform" pos="-1.75 0.44 0.40">
      <freejoint name="fj_part_platform"/>
      <geom name="g_part_platform" type="box" size="0.24 0.24 0.03" mass="1.5" rgba="0.82 0.86 0.90 1"/>
    </body>

{scissor_xml}

    <!-- Replicated Worker Robot (Unit-02) on 1F -->
    <body name="replica_robot" pos="-0.85 0.95 0.10">
      <joint name="j_rep_x" type="slide" axis="1 0 0" range="-0.9 1.6" damping="12.0"/>
      <joint name="j_rep_y" type="slide" axis="0 1 0" range="-1.2 0.3" damping="12.0"/>
      <geom name="rep_base" type="box" size="0.21 0.21 0.08" mass="6.0" rgba="0.14 0.78 0.56 0.0"/>
      <geom name="rep_torso" type="cylinder" pos="0 0 0.26" size="0.11 0.18" mass="3.0" rgba="0.20 0.68 0.88 0.0"/>
      <geom name="rep_head" type="sphere" pos="0 0 0.52" size="0.105" mass="1.0" rgba="0.15 0.92 0.62 0.0"/>
      <body name="rep_arm" pos="0.14 0 0.32">
        <joint name="j_rep_arm" type="hinge" axis="0 1 0" range="-1.2 1.2" damping="2.0"/>
        <geom name="rep_arm_geom" type="capsule" fromto="0 0 0 0.32 0 0.12" size="0.036" mass="1.0" rgba="0.95 0.68 0.15 0.0"/>
      </body>
    </body>

    <!-- ==================== 2F: R&D LAB & RL TRAINING DECK ==================== -->
    <geom name="rnd_table" type="box" pos="-0.6 0.2 3.35" size="0.88 0.52 0.35" rgba="0.16 0.22 0.30 1"/>
    <geom name="rnd_holo_pad" type="box" pos="-0.6 0.2 3.72" size="0.60 0.36 0.02" rgba="0.08 0.82 0.98 0.90"/>
    <!-- Holographic mini-model of scissor lift floating above 2F desk -->
    <geom name="rnd_holo_base" type="box" pos="-0.6 0.2 3.85" size="0.14 0.14 0.02" rgba="0.18 0.92 1.0 0.55"/>
    <geom name="rnd_holo_x1" type="capsule" fromto="-0.70 0.2 3.87 -0.50 0.2 4.08" size="0.01" rgba="0.18 0.92 1.0 0.65"/>
    <geom name="rnd_holo_x2" type="capsule" fromto="-0.50 0.2 3.87 -0.70 0.2 4.08" size="0.01" rgba="0.18 0.92 1.0 0.65"/>
    <geom name="rnd_holo_top" type="box" pos="-0.6 0.2 4.10" size="0.15 0.15 0.015" rgba="0.18 0.92 1.0 0.55"/>
    <geom name="rnd_beacon" type="sphere" pos="-1.8 0.8 4.4" size="0.14" rgba="0.15 0.45 0.65 1"/>

    <!-- 2F RL Testbench Robot Arm -->
    <body name="rnd_test_arm_base" pos="0.75 0.15 3.08">
      <geom name="rnd_arm_pedestal" type="cylinder" size="0.15 0.08" rgba="0.28 0.34 0.42 1"/>
      <body name="rnd_arm_link1" pos="0 0 0.10">
        <joint name="j_rnd_yaw" type="hinge" axis="0 0 1" range="-3.14 3.14" damping="1.5"/>
        <geom type="capsule" fromto="0 0 0 0 0 0.45" size="0.045" mass="1.5" rgba="0.20 0.72 0.92 1"/>
        <body name="rnd_arm_link2" pos="0 0 0.45">
          <joint name="j_rnd_pitch" type="hinge" axis="0 1 0" range="-1.4 1.4" damping="1.5"/>
          <geom type="capsule" fromto="0 0 0 0.40 0 0.15" size="0.036" mass="1.0" rgba="0.95 0.60 0.15 1"/>
        </body>
      </body>
    </body>

    <!-- ==================== 3F: SCANDINAVIAN LIVING ROOM ==================== -->
    <geom name="home_rug" type="box" pos="-0.6 0.1 6.005" size="1.45 0.95 0.005" rgba="0.82 0.79 0.74 1"/>
    <geom name="home_sofa_base" type="box" pos="-1.85 0.95 6.22" size="0.56 0.34 0.20" rgba="0.28 0.38 0.52 1"/>
    <geom name="home_sofa_back" type="box" pos="-1.85 1.24 6.54" size="0.56 0.08 0.30" rgba="0.24 0.34 0.48 1"/>
    <geom name="home_cushion_1" type="box" pos="-2.08 1.08 6.46" size="0.16 0.08 0.14" rgba="0.88 0.62 0.32 1"/>
    <geom name="home_cushion_2" type="box" pos="-1.62 1.08 6.46" size="0.16 0.08 0.14" rgba="0.72 0.78 0.84 1"/>
    <geom name="home_table" type="box" pos="0.55 0.95 6.25" size="0.45 0.30 0.25" rgba="0.52 0.36 0.24 1"/>
    <geom name="home_plant_pot" type="cylinder" pos="1.15 1.10 6.18" size="0.12 0.16" rgba="0.76 0.42 0.28 1"/>
    <geom name="home_plant_leaf" type="sphere" pos="1.15 1.10 6.48" size="0.22" rgba="0.22 0.58 0.32 1"/>

    <!-- Designer Ceiling Light Fixture & Broken Bulb (z = 8.42m) -->
    <geom name="bulb_mount" type="cylinder" pos="-0.8 0.0 8.84" size="0.18 0.05" material="brass_mat"/>
    <geom name="bulb_stem" type="cylinder" pos="-0.8 0.0 8.64" size="0.022 0.16" material="brass_mat"/>
    <geom name="bulb_shade" type="cylinder" pos="-0.8 0.0 8.52" size="0.22 0.03" rgba="0.20 0.22 0.26 1"/>
    <geom name="ceiling_bulb" type="sphere" pos="-0.8 0.0 8.42" size="0.11" rgba="0.95 0.18 0.15 1"/>
    <site name="bulb_target" pos="-0.8 0.0 8.32" size="0.05" rgba="1 0.2 0.2 0.6"/>

    <!-- 3F Home Mobile Manipulator Robot (with First-Person Egocentric Camera!) -->
    <body name="home_robot" pos="0.20 -0.25 6.08">
      <joint name="j_home_x" type="slide" axis="1 0 0" range="-2.1 1.3" damping="14.0"/>
      <joint name="j_home_y" type="slide" axis="0 1 0" range="-1.0 1.0" damping="14.0"/>
      <joint name="j_home_z" type="slide" axis="0 0 1" range="0.0 1.65" damping="18.0"/>
      <geom name="home_base" type="cylinder" size="0.20 0.08" mass="8.0" rgba="0.94 0.95 0.97 1"/>
      <geom name="home_base_trim" type="cylinder" pos="0 0 0.02" size="0.205 0.02" mass="0.2" rgba="0.14 0.78 0.92 1"/>
      <geom name="home_torso" type="cylinder" pos="0 0 0.34" size="0.12 0.26" mass="5.0" rgba="0.90 0.92 0.96 1"/>
      <geom name="home_visor" type="box" pos="0 -0.10 0.56" size="0.095 0.04 0.045" rgba="0.10 0.82 0.96 1"/>
      <!-- First-person egocentric camera looking forward & slightly upward toward ceiling bulb -->
      <camera name="ego_home_cam" pos="0 -0.14 0.58" xyaxes="1 0 0 0 -0.55 0.83" fovy="76"/>
      <body name="home_arm_upper" pos="0 0 0.58">
        <joint name="j_home_shoulder" type="hinge" axis="0 1 0" range="-1.57 1.57" damping="3.0"/>
        <geom name="home_upper_geom" type="capsule" fromto="0 0 0 0 0 0.36" size="0.038" mass="1.5" rgba="0.18 0.66 0.92 1"/>
        <body name="home_arm_fore" pos="0 0 0.36">
          <joint name="j_home_elbow" type="hinge" axis="0 1 0" range="-1.57 1.57" damping="2.0"/>
          <geom name="home_fore_geom" type="capsule" fromto="0 0 0 0 0 0.32" size="0.030" mass="1.0" rgba="0.96 0.58 0.14 1"/>
          <site name="home_tcp" pos="0 0 0.34" size="0.045" rgba="0.1 1 0.4 1"/>
        </body>
      </body>
    </body>
  </worldbody>

  <actuator>
    <!-- Elevator -->
    <position name="act_elevator_z" joint="j_elevator_z" kp="4000" kv="350" ctrlrange="0.0 6.0"/>

    <!-- 1F Gantry Assembly Robot -->
    <position name="act_gantry_x" joint="j_gantry_x" kp="400" kv="50" ctrlrange="-1.55 1.55"/>
    <position name="act_gantry_y" joint="j_gantry_y" kp="400" kv="50" ctrlrange="-0.65 0.65"/>
    <position name="act_gantry_z" joint="j_gantry_z" kp="600" kv="70" ctrlrange="-1.85 0.0"/>

    <!-- Scissor Lift -->
    <position name="act_lift_x" joint="j_lift_x" kp="500" kv="65" ctrlrange="-2.0 2.4"/>
    <position name="act_lift_y" joint="j_lift_y" kp="500" kv="65" ctrlrange="-1.1 1.1"/>
    <position name="act_lift_z" joint="j_lift_z" kp="4000" kv="350" ctrlrange="-0.1 6.2"/>
    <position name="act_scissor_ext" joint="j_scissor_ext" kp="2000" kv="200" ctrlrange="0.0 1.40"/>

    <!-- Replicated Worker Robot (Unit-02) -->
    <position name="act_rep_x" joint="j_rep_x" kp="220" kv="35" ctrlrange="-0.9 1.6"/>
    <position name="act_rep_y" joint="j_rep_y" kp="220" kv="35" ctrlrange="-1.2 0.3"/>
    <position name="act_rep_arm" joint="j_rep_arm" kp="120" kv="18" ctrlrange="-1.2 1.2"/>

    <!-- 2F R&D Testbench Arm -->
    <position name="act_rnd_yaw" joint="j_rnd_yaw" kp="80" kv="12" ctrlrange="-3.14 3.14"/>
    <position name="act_rnd_pitch" joint="j_rnd_pitch" kp="80" kv="12" ctrlrange="-1.4 1.4"/>

    <!-- 3F Home Robot -->
    <position name="act_home_x" joint="j_home_x" kp="500" kv="65" ctrlrange="-2.1 1.3"/>
    <position name="act_home_y" joint="j_home_y" kp="500" kv="65" ctrlrange="-1.0 1.0"/>
    <position name="act_home_z" joint="j_home_z" kp="3000" kv="280" ctrlrange="0.0 1.65"/>
    <position name="act_home_shoulder" joint="j_home_shoulder" kp="220" kv="28" ctrlrange="-1.57 1.57"/>
    <position name="act_home_elbow" joint="j_home_elbow" kp="180" kv="24" ctrlrange="-1.57 1.57"/>
  </actuator>
</mujoco>
"""
