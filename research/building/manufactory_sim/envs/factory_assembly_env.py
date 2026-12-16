"""Gymnasium MuJoCo RL Environment: 1F Factory Gantry Assembly Task.

Trains the 1F Gantry Robot to move modular parts (chassis/scissor/platform)
from randomized staging positions on the raw materials table to the 1F
assembly pad with smooth, accurate physical control.
"""

from __future__ import annotations

from typing import Any

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from manufactory_sim.building_mjcf import build_three_story_mjcf


class FactoryAssemblyEnv(gym.Env):
    """RL Environment for 1F Manufactory Gantry pick-and-place assembly."""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 30}

    def __init__(self, render_mode: str | None = None, max_steps: int = 160) -> None:
        super().__init__()
        self.render_mode = render_mode
        self.max_steps = max_steps
        self.xml = build_three_story_mjcf()
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)

        self.act_gx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_gantry_x")
        self.act_gy = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_gantry_y")
        self.act_gz = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_gantry_z")
        self.tcp_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "gantry_tcp")
        self.part_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "part_chassis")
        self.part_qadr = self.model.jnt_qposadr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "fj_part_chassis")
        ]
        self.part_vadr = self.model.jnt_dofadr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "fj_part_chassis")
        ]

        # Action: normalized target delta/position for [gantry_x, gantry_y, gantry_z]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(3,), dtype=np.float32)
        # Observation: [tcp_xyz (3), part_xyz (3), goal_xyz (3), tcp_to_target (3), grasped (1)]
        self.observation_space = spaces.Box(low=-10.0, high=10.0, shape=(13,), dtype=np.float32)

        self.goal_pos = np.array([0.0, 0.0, 0.16], dtype=np.float64)
        self.grasped = False
        self.step_count = 0
        self._renderer: mujoco.Renderer | None = None

    def _get_obs(self) -> np.ndarray:
        tcp = self.data.site_xpos[self.tcp_site].copy()
        part = self.data.xpos[self.part_body].copy()
        active_target = self.goal_pos if self.grasped else part + np.array([0.0, 0.0, 0.08])
        delta = active_target - tcp
        return np.concatenate([tcp, part, self.goal_pos, delta, [float(self.grasped)]]).astype(
            np.float32
        )

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        self.grasped = False
        self.step_count = 0

        # Randomize part staging position slightly on the raw materials table
        rx = float(self.np_random.uniform(-1.85, -1.55))
        ry = float(self.np_random.uniform(-0.45, 0.35))
        self.data.qpos[self.part_qadr : self.part_qadr + 3] = [rx, ry, 0.42]
        self.data.qpos[self.part_qadr + 3 : self.part_qadr + 7] = [1.0, 0.0, 0.0, 0.0]

        # Randomize assembly pad target slightly
        gx = float(self.np_random.uniform(-0.20, 0.20))
        gy = float(self.np_random.uniform(-0.20, 0.20))
        self.goal_pos = np.array([gx, gy, 0.16], dtype=np.float64)

        mujoco.mj_forward(self.model, self.data)
        return self._get_obs(), {}

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        # Map [-1, 1] directly to gantry joint ranges
        self.data.ctrl[self.act_gx] = action[0] * 1.55
        self.data.ctrl[self.act_gy] = action[1] * 0.65
        self.data.ctrl[self.act_gz] = -0.925 + action[2] * 0.925  # [-1.85, 0.0]

        for _ in range(8):
            if self.grasped:
                tcp = self.data.site_xpos[self.tcp_site]
                self.data.qpos[self.part_qadr : self.part_qadr + 3] = tcp - np.array([0.0, 0.0, 0.06])
                self.data.qvel[self.part_vadr : self.part_vadr + 6] = 0.0
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1
        tcp = self.data.site_xpos[self.tcp_site]
        part = self.data.xpos[self.part_body]

        dist_tcp_part = float(np.linalg.norm(tcp - (part + np.array([0.0, 0.0, 0.06]))))
        if not self.grasped and dist_tcp_part < 0.20:
            self.grasped = True

        dist_part_goal = float(np.linalg.norm(part - self.goal_pos))

        if not self.grasped:
            reward = -dist_tcp_part
        else:
            reward = 1.0 - dist_part_goal

        success = self.grasped and dist_part_goal < 0.18
        if success:
            reward += 10.0

        terminated = bool(success)
        truncated = self.step_count >= self.max_steps
        info = {
            "is_success": success,
            "grasped": self.grasped,
            "dist_part_goal": dist_part_goal,
        }
        return self._get_obs(), float(reward), terminated, truncated, info

    def render(self) -> np.ndarray | None:
        if self.render_mode != "rgb_array":
            return None
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=480, width=720)
        self._renderer.update_scene(self.data, camera="cam_1f")
        return self._renderer.render()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
