"""CLI entry point for the 3-Story MuJoCo Manufactory Simulation.

Examples:
  # 1. Run default "fix ceiling bulb" closed-loop & record MP4 video:
  uv run python run_building.py --prompt "天花板灯泡坏了，帮我修好" --record outputs/bulb_mission.mp4

  # 2. Run "robot builds robot" replication closed-loop:
  uv run python run_building.py --prompt "工厂产能不足，在1楼造一台新机器人" --record outputs/robot_replication.mp4

  # 3. Plug in your PPO-trained RL policy for 3F execution:
  uv run python run_building.py --prompt "帮我换天花板灯泡" --policy checkpoints/ppo_home_bulb.zip --record outputs/bulb_rl.mp4

  # 4. Open interactive 3D MuJoCo viewer (on macOS run with mjpython):
  uv run mjpython run_building.py --viewer
"""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import mujoco.viewer

from manufactory_sim.building_mjcf import build_three_story_mjcf
from manufactory_sim.orchestrator import BuildingOrchestrator


def launch_interactive_viewer() -> None:
    """Open the 3-story building in MuJoCo's native interactive 3D viewer."""
    model = mujoco.MjModel.from_xml_string(build_three_story_mjcf())
    data = mujoco.MjData(model)
    print("Launching MuJoCo 3D Viewer (1F Factory / 2F R&D / 3F Living)...")
    print("Tip: Press Tab or '[' / ']' to switch cameras: overview / cam_1f / cam_2f / cam_3f.")
    mujoco.viewer.launch(model, data)


def main() -> None:
    parser = argparse.ArgumentParser(description="3-Story MuJoCo Manufactory Simulator")
    parser.add_argument(
        "--prompt",
        type=str,
        default="天花板灯泡坏了，帮我修好",
        help="Open-ended prompt from 3F Living Room (or 1F Factory).",
    )
    parser.add_argument(
        "--record",
        type=Path,
        default=None,
        help="Optional output video path (.mp4 or .gif).",
    )
    parser.add_argument(
        "--policy",
        type=Path,
        default=None,
        help="Optional trained PPO policy (.zip) to drive 3F execution.",
    )
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="Launch interactive 3D MuJoCo viewer (use `uv run mjpython` on macOS).",
    )
    parser.add_argument(
        "--interactive",
        action="store_true",
        help="Interactive prompt loop: type any prompt to trigger 3F->2F->1F->3F.",
    )
    args = parser.parse_args()

    if args.viewer:
        launch_interactive_viewer()
        return

    orch = BuildingOrchestrator(policy_path=args.policy)

    if args.interactive:
        print("3-Story Manufactory Interactive Mode (type 'quit' to exit)")
        print("Try: '天花板灯泡坏了，帮我修好' or '工厂产能不足，造一台新机器人'")
        idx = 1
        while True:
            try:
                prompt = input("\n[3F Prompt] > ").strip()
            except (EOFError, KeyboardInterrupt):
                break
            if not prompt or prompt.lower() in {"quit", "exit", "q"}:
                break
            rec = Path(f"outputs/mission_{idx}.mp4") if args.record is not None else None
            orch.run_mission(prompt, record_path=rec)
            idx += 1
        return

    res = orch.run_mission(args.prompt, record_path=args.record)
    print("\n--- Mission Summary ---")
    print(f"Product Built      : {res.blueprint.product_name}")
    print(f"Standalone MJCF    : {res.exported_mjcf_path}")
    print(f"Used RL Policy     : {res.used_rl_policy}")
    print(f"3F Bulb Fixed      : {res.bulb_fixed} (min dist: {res.min_bulb_distance_m:.3f}m)")
    print(f"1F Unit-02 Online  : {res.replicated_robot_active}")
    if res.video_path:
        print(f"Rendered Video     : {res.video_path}")


if __name__ == "__main__":
    main()
