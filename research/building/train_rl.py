"""Real PPO Reinforcement Learning Training Script for Manufactory Sim.

Trains robots inside the MuJoCo physics simulation using Stable-Baselines3 PPO:
  - task `home_bulb`: 3F Home Robot + Scissor Lift high-reach ceiling bulb repair
  - task `factory_assembly`: 1F Gantry Robot modular part pick-and-place assembly

Usage:
  uv run python train_rl.py --task home_bulb --timesteps 25000 --render-eval
  uv run python train_rl.py --task factory_assembly --timesteps 25000 --render-eval
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv

from manufactory_sim.envs import FactoryAssemblyEnv, HomeBulbFixEnv
from manufactory_sim.render_utils import annotate_frame, save_video


def make_env(task: str, render_mode: str | None = None):
    if task == "home_bulb":
        return HomeBulbFixEnv(render_mode=render_mode)
    if task == "factory_assembly":
        return FactoryAssemblyEnv(render_mode=render_mode)
    raise ValueError(f"Unknown task: {task}")


def evaluate_policy(
    model: PPO,
    task: str,
    episodes: int = 5,
    video_path: Path | None = None,
) -> tuple[float, float]:
    env = make_env(task, render_mode="rgb_array" if video_path else None)
    rewards: list[float] = []
    successes = 0
    frames: list[np.ndarray] = []

    for ep in range(episodes):
        obs, _ = env.reset(seed=100 + ep)
        ep_rew = 0.0
        done = False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            ep_rew += float(reward)
            done = terminated or truncated

            if video_path is not None and ep == 0:
                rgb = env.render()
                if rgb is not None:
                    badge = "3F RL EVAL" if task == "home_bulb" else "1F RL EVAL"
                    frames.append(
                        annotate_frame(
                            rgb,
                            f"Trained PPO Policy: {task}",
                            f"Episode reward: {ep_rew:.1f} | Success: {info.get('is_success', False)}",
                            floor_badge=badge,
                        )
                    )
        rewards.append(ep_rew)
        if info.get("is_success", False):
            successes += 1

    env.close()
    if video_path is not None and frames:
        save_video(frames, video_path, fps=20)

    return float(np.mean(rewards)), successes / max(1, episodes)


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PPO RL agents in Manufactory MuJoCo Sim")
    parser.add_argument(
        "--task",
        choices=["home_bulb", "factory_assembly"],
        default="home_bulb",
        help="Which physics task to train.",
    )
    parser.add_argument(
        "--timesteps",
        type=int,
        default=24000,
        help="Total PPO training timesteps.",
    )
    parser.add_argument(
        "--save-dir",
        type=Path,
        default=Path("checkpoints"),
        help="Directory to save trained PPO policy weights.",
    )
    parser.add_argument(
        "--render-eval",
        action="store_true",
        help="Render an evaluation rollout video of the trained policy.",
    )
    args = parser.parse_args()

    print(f"[RL TRAIN] Initializing MuJoCo Gymnasium env: {args.task}")
    vec_env = DummyVecEnv([lambda: make_env(args.task)])

    model = PPO(
        "MlpPolicy",
        vec_env,
        learning_rate=3e-4,
        n_steps=512,
        batch_size=64,
        n_epochs=10,
        gamma=0.98,
        verbose=1,
        seed=77,
        device="cpu",
    )

    # Baseline before training
    pre_rew, pre_sr = evaluate_policy(model, args.task, episodes=5)
    print(f"[RL EVAL - BEFORE] Mean Reward: {pre_rew:.2f} | Success Rate: {pre_sr * 100:.0f}%")

    # Train!
    print(f"[RL TRAIN] Training PPO for {args.timesteps} timesteps...")
    model.learn(total_timesteps=args.timesteps)

    args.save_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = args.save_dir / f"ppo_{args.task}.zip"
    model.save(str(ckpt_path))
    print(f"[RL TRAIN] Saved PPO checkpoint to: {ckpt_path}")

    # Evaluate after training
    vid_path = Path(f"outputs/rl_eval_{args.task}.mp4") if args.render_eval else None
    post_rew, post_sr = evaluate_policy(model, args.task, episodes=5, video_path=vid_path)
    print(f"[RL EVAL - AFTER ] Mean Reward: {post_rew:.2f} | Success Rate: {post_sr * 100:.0f}%")
    if vid_path:
        print(f"[RL EVAL] Saved rollout video to: {vid_path}")


if __name__ == "__main__":
    main()
