import torch
from torch import nn


class Lite(nn.Module):
    """Three aligned camera slots (head RGB-D + both palm RGB), nine causal robot states."""

    def __init__(self):
        super().__init__()
        self.register_buffer("center", torch.zeros(39))
        self.register_buffer("scale", torch.ones(39))
        self.vision = nn.Sequential(
            nn.Conv2d(10, 24, 5, 2, 2),
            nn.GroupNorm(4, 24),
            nn.SiLU(),
            nn.Conv2d(24, 48, 3, 2, 1),
            nn.GroupNorm(6, 48),
            nn.SiLU(),
            nn.Conv2d(48, 64, 3, 2, 1),
            nn.GroupNorm(8, 64),
            nn.SiLU(),
            nn.AvgPool2d(2),
            nn.Flatten(),
            nn.Linear(768, 128),
            nn.SiLU(),
        )
        self.temporal = nn.Sequential(
            nn.Linear(351, 256),
            nn.LayerNorm(256),
            nn.SiLU(),
            nn.Linear(256, 128),
            nn.SiLU(),
        )
        self.touch = nn.Sequential(
            nn.Linear(54, 64), nn.SiLU(), nn.Linear(64, 32), nn.SiLU()
        )
        self.head = nn.Sequential(nn.Linear(288, 128), nn.SiLU(), nn.Linear(128, 5))
        self.residual = nn.Linear(6, 3)
        nn.init.zeros_(self.residual.weight)
        nn.init.zeros_(self.residual.bias)

    def forward(self, image, state):
        v = self.vision(image.float() / 255.0)
        x = ((state - self.center) / self.scale).clamp(-6, 6)
        q = self.temporal(x.flatten(1))
        h = self.touch(state[:, :, 33:].flatten(1))
        out = self.head(torch.cat([v, q, h], 1))
        return torch.cat([out[:, :3] + self.residual(state[:, -1, 33:]), out[:, 3:]], 1)
