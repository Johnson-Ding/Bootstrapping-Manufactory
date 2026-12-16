"""Gymnasium MuJoCo RL Environment: 3F Home Robot + Scissor Lift Bulb Repair.

Once 1F Manufactory has built the Autonomous Scissor Lift and delivered it
to 3F via the freight elevator, this environment trains the 3F Home Robot
to coordinate:
  1. Mobile base XY positioning under the ceiling bulb,
  2. Actuated scissor lift elevation (+1.40m vertical reach),
  3. 2-DOF manipulator shoulder/elbow angles
so its end-effector physically touches and fixes the ceiling light bulb.
"""

from __future__ import annotations

from typing import Any

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from manufactory_sim.building_mjcf import build_three_story_mjcf
from manufactory_sim.procedural_assets import get_scissor_lift_geom_names


class HomeBulbFixEnv(gym.Env):
    """RL Environment for 3F high-reach ceiling bulb repair with scissor lift."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 30}

    def __init__(self, render_mode: str | None = None, max_steps: int = 140) -> None:
        super().__init__()
        self.render_mode = render_mode
        self.max_steps = max_steps
        self.xml = build_three_story_mjcf()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)

        self.act_hx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_home_x")
        self.act_hy = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_home_y")
        self.act_hz = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_home_z")
        self.act_sh = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_home_shoulder"
        )
        self.act_el = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_home_elbow")
        self.act_lx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_lift_x")
        self.act_ly = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_lift_y")
        self.act_lz = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_lift_z")
        self.act_se = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_scissor_ext"
        )

        self.tcp_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "home_tcp")
        self.bulb_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "bulb_target")
        self.bulb_geom = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ceiling_bulb")

        # Make parametric scissor lift visible on 3F for this training task
        for gname in get_scissor_lift_geom_names():
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, gname)
            self.model.geom_rgba[gid, 3] = 1.0

        # Action: [home_x, home_y, scissor_lift_height, shoulder_angle, elbow_angle]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(5,), dtype=np.float32)
        # Observation: [tcp_xyz (3), bulb_xyz (3), delta_xyz (3), joint_state (5)]
        self.observation_space = spaces.Box(low=-12.0, high=12.0, shape=(14,), dtype=np.float32)

        self.step_count = 0
        self.bulb_fixed = False
        self._renderer: mujoco.Renderer | None = None

    def _get_obs(self) -> np.ndarray:
        tcp = self.data.site_xpos[self.tcp_site].copy()
        bulb = self.data.site_xpos[self.bulb_site].copy()
        delta = bulb - tcp
        joints = np.array(
            [
                self.data.ctrl[self.act_hx],
                self.data.ctrl[self.act_hy],
                self.data.ctrl[self.act_se],
                self.data.ctrl[self.act_sh],
                self.data.ctrl[self.act_el],
            ],
            dtype=np.float64,
        )
        return np.concatenate([tcp, bulb, delta, joints]).astype(np.float32)

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.step_count = 0
        self.bulb_fixed = False
        self.model.geom_rgba[self.bulb_geom] = np.array([0.95, 0.18, 0.15, 1.0])

        # Stage the delivered scissor lift + home robot on 3F at a randomized XY start
        start_x = float(self.np_random.uniform(-0.4, 0.7))
        start_y = float(self.np_random.uniform(-0.5, 0.5))

        j_lx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_lift_x")
        j_ly = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_lift_y")
        j_lz = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_lift_z")
        j_hx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_home_x")
        j_hy = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_home_y")
        j_hz = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "j_home_z")

        self.data.qpos[self.model.jnt_qposadr[j_lx]] = start_x
        self.data.qpos[self.model.jnt_qposadr[j_ly]] = start_y
        self.data.qpos[self.model.jnt_qposadr[j_lz]] = 6.00
        self.data.qpos[self.model.jnt_qposadr[j_hx]] = start_x - 0.20
        self.data.qpos[self.model.jnt_qposadr[j_hy]] = start_y + 0.25
        self.data.qpos[self.model.jnt_qposadr[j_hz]] = 0.26

        self.data.ctrl[self.act_lz] = 6.00
        self.data.ctrl[self.act_lx] = start_x
        self.data.ctrl[self.act_ly] = start_y
        self.data.ctrl[self.act_hx] = start_x - 0.20
        self.data.ctrl[self.act_hy] = start_y + 0.25
        self.data.ctrl[self.act_hz] = 0.26

        mujoco.mj_forward(self.model, self.data)
        return self._get_obs(), {}

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)

        # Target world XY for the docked scissor lift + home robot
        target_world_x = -0.35 + action[0] * 1.15  # [-1.50, 0.80]
        target_world_y = action[1] * 0.65  # [-0.65, 0.65]
        lift_ext = (action[2] + 1.0) * 0.70  # [0.0, 1.40]
        shoulder = action[3] * 1.2
        elbow = action[4] * 1.2

        # Keep scissor lift docked at 3F (z=6.0) and home robot riding on its deck
        self.data.ctrl[self.act_lz] = 6.00
        self.data.ctrl[self.act_lx] = target_world_x
        self.data.ctrl[self.act_ly] = target_world_y
        self.data.ctrl[self.act_se] = lift_ext

        # home_robot body origin is at (0.20, -0.25, 6.08)
        self.data.ctrl[self.act_hx] = target_world_x - 0.20
        self.data.ctrl[self.act_hy] = target_world_y + 0.25
        self.data.ctrl[self.act_hz] = 0.26 + lift_ext
        self.data.ctrl[self.act_sh] = shoulder
        self.data.ctrl[self.act_el] = elbow

        for _ in range(8):
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1
        tcp = self.data.site_xpos[self.tcp_site]
        bulb = self.data.site_xpos[self.bulb_site]
        dist = float(np.linalg.norm(tcp - bulb))

        reward = -dist - 0.02 * float(np.sum(action**2))
        success = dist < 0.16
        if success:
            self.bulb_fixed = True
            self.model.geom_rgba[self.bulb_geom] = np.array([1.0, 0.94, 0.32, 1.0])
            reward += 15.0

        terminated = bool(success)
        truncated = self.step_count >= self.max_steps
        return (
            self._get_obs(),
            float(reward),
            terminated,
            truncated,
            {"is_success": success, "distance_to_bulb": dist},
        )

    def render(self) -> np.ndarray | None:
        if self.render_mode != "rgb_array":
            return None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=480, width=720)
        self._renderer.update_scene(self.data, camera="cam_3f")
        return self._renderer.render()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
