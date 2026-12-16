"""Train the Lite policy on a compatible, locally supplied simulation pack."""

import argparse
from pathlib import Path
import numpy as np
import torch
from torch.nn import functional as F
from .model import Lite


def train(data, output, device="cpu", epochs=24):
    torch.manual_seed(77)
    torch.set_num_threads(4)
    with np.load(data, allow_pickle=False) as a:
        x, y, image, idx, val = [
            torch.from_numpy(a[k]) for k in ("x", "y", "view", "idx", "val")
        ]
    n = len(x)
    if (
        x.shape != (n, 9, 39)
        or y.shape != (n, 7)
        or image.shape[1:] != (10, 48, 64)
        or idx.shape != (n,)
        or val.shape != (n,)
    ):
        raise ValueError("sensor pack dimensions")
    if (
        not torch.isfinite(x).all()
        or not torch.isfinite(y).all()
        or x.dtype != torch.float32
        or y.dtype != torch.float32
        or image.dtype != torch.uint8
    ):
        raise ValueError("invalid input")
    if (
        idx.dtype not in (torch.int32, torch.int64)
        or idx.min() < 0
        or idx.max() >= len(image)
    ):
        raise ValueError("view index")
    idx = idx.long()
    train, valid = [torch.where(val == v)[0] for v in [0, 1]]
    if (
        not len(train)
        or not len(valid)
        or len(train) + len(valid) != n
        or set(idx[train].tolist()) & set(idx[valid].tolist())
    ):
        raise ValueError("empty, invalid or overlapping split")
    output.mkdir(parents=True, exist_ok=False)
    m = Lite()
    m.center.copy_(x[train].mean((0, 1)))
    m.scale.copy_(x[train].std((0, 1)).clamp(min=0.05))
    m = m.to(device)
    bs = 256
    opt = torch.optim.AdamW(m.parameters(), lr=0.0009, weight_decay=0.01)
    sched = torch.optim.lr_scheduler.OneCycleLR(
        opt,
        max_lr=0.001,
        epochs=epochs,
        steps_per_epoch=len(train.split(bs)),
        pct_start=0.12,
    )

    def batch(b):
        p = m(image[idx[b]].to(device), x[b].to(device))
        t = y[b].to(device)
        mask = (t[:, 0] != 99).float()
        d = (p[:, :3] - t[:, :3].clamp(-3, 3)).abs().mean(1)
        sums = [(d * mask).sum(), mask.sum()]
        for k, j in [(3, 3), (4, 5)]:
            z = t[:, j + 1]
            sums.extend(
                [
                    (
                        F.binary_cross_entropy_with_logits(
                            p[:, k], t[:, j], reduction="none"
                        )
                        * z
                    ).sum(),
                    z.sum(),
                    (((p[:, k] > 0) != t[:, j]) * z).sum(),
                ]
            )
        s = torch.stack(sums)
        return s[0] / s[1].clamp_min(1) + 0.38 * (
            s[2] / s[3].clamp_min(1) + s[5] / s[6].clamp_min(1)
        ), s.detach()

    def reduce(stats):
        a, b, c, d, e, f, g, h = torch.stack(stats).sum(0).cpu().tolist()
        if min(b, d, g) <= 0:
            raise ValueError("each split needs labels for each objective")
        return [a / b + 0.38 * (c / d + f / g), a / b, e / d, h / g]

    best = float("inf")
    steps = 0
    for epoch in range(1, epochs + 1):
        m.train()
        stats = []
        for b in train[torch.randperm(len(train))].split(bs):
            opt.zero_grad(set_to_none=True)
            loss, s = batch(b)
            loss.backward()
            norm = torch.nn.utils.clip_grad_norm_(m.parameters(), 1.0)
            opt.step()
            sched.step()
            steps += 1
            stats.append(s)
        m.eval()
        with torch.no_grad():
            vs = [batch(b)[1] for b in valid.split(bs)]
        tr = reduce(stats)
        va = reduce(vs)
        assert np.isfinite(tr + va).all()
        score = va[1] + 0.5 * va[2] + 0.2 * va[3]
        if score < best:
            best = score
            np.savez(
                output / "best.npz",
                **{k: v.detach().cpu().numpy() for k, v in m.state_dict().items()},
            )
        print(epoch, tr[0], va[0], score)
    return best


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("data", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    train(args.data, args.output, args.device)
