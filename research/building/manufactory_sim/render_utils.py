"""Offscreen MuJoCo rendering & HUD overlay utilities."""

from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw


def annotate_frame(
    frame: np.ndarray,
    title: str,
    subtitle: str = "",
    floor_badge: str = "ALL FLOORS",
) -> np.ndarray:
    """Draw a crisp top HUD bar on a rendered RGB frame."""
    img = Image.fromarray(frame)
    draw = ImageDraw.Draw(img, "RGBA")
    w, h = img.size

    # Top translucent banner
    draw.rectangle([(0, 0), (w, 56)], fill=(12, 16, 24, 200))
    draw.rectangle([(0, 56), (w, 58)], fill=(38, 180, 230, 220))
    draw.text((16, 10), f"[{floor_badge}]  {title}", fill=(240, 246, 255, 255))
    if subtitle:
        draw.text((16, 32), subtitle, fill=(165, 210, 235, 255))

    # Right-side floor legend
    legend_x = w - 195
    draw.rectangle([(legend_x - 8, 66), (w - 8, 134)], fill=(12, 16, 24, 165))
    draw.text((legend_x, 72), "3F  Living (Prompt)", fill=(255, 215, 130, 255))
    draw.text((legend_x, 92), "2F  R&D (Blueprint/RL)", fill=(100, 220, 255, 255))
    draw.text((legend_x, 112), "1F  Manufactory", fill=(120, 240, 175, 255))

    return np.asarray(img)


def save_video(frames: list[np.ndarray], out_path: Path, fps: int = 24) -> Path:
    """Save RGB frames as MP4 (or GIF if suffix is .gif)."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.suffix.lower() == ".gif":
        imageio.mimsave(str(out_path), frames, fps=fps, loop=0)
    else:
        with imageio.get_writer(
            str(out_path),
            fps=fps,
            codec="libx264",
            pixelformat="yuv420p",
            quality=7,
            output_params=["-movflags", "+faststart"],
        ) as writer:
            for f in frames:
                writer.append_data(f)
    return out_path
