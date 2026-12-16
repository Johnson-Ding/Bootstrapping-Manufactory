"""Local System 0 trajectory fine-tuning. Optional CPU PyTorch, trusted model factory."""

import argparse, hashlib, importlib.util, json
from pathlib import Path
import numpy as np
import torch
from torch import nn
from intake import sha, write_json, read_json

RULES = {
    "residual_clip_mrad": 2.5,
    "clearance_span_mm": 22.5,
    "hazard_logit_threshold": 0.0,
}


def check(ok, message):
    if not ok:
        raise ValueError(message)


class Mini(nn.Module):
    def __init__(self):
        super().__init__()
        self.action = nn.Linear(39, 5)
        nn.init.zeros_(self.action.weight)
        nn.init.zeros_(self.action.bias)

    def forward(self, view, x):
        return self.action(x[:, -1])


def dataset(file, index):
    with np.load(file, allow_pickle=False) as a:
        x, y, v, idx = [a[k] for k in ("x", "y", "view", "idx")]
        val = a["val"] if "val" in a else None
    n = len(x)
    check(
        x.shape == (n, 9, 39)
        and y.shape == (n, 7)
        and v.shape[1:] == (10, 48, 64)
        and v.dtype == np.uint8,
        "Wrong sensor or target dimensions",
    )
    check(
        idx.shape == (n,)
        and idx.dtype.kind in "iu"
        and n > 0
        and idx.min() >= 0
        and idx.max() < len(v),
        "Invalid view index",
    )
    check(
        np.isfinite(x).all()
        and np.isfinite(y).all()
        and np.isin(y[:, 3:], [0, 1]).all(),
        "Malformed targets",
    )
    rows = read_json(index)
    splits = {k: [] for k in ("train", "history", "holdout")}
    used = {}
    frames = {}
    seen = {}
    start = 0
    counts = {}
    check(isinstance(rows, list), "Expected ordered source records")
    for r in rows:
        origin, split, kind, count = [r[k] for k in ("origin", "split", "kind", "n")]
        check(
            type(origin) == str
            and origin.strip()
            and split in splits
            and type(count) == int
            and 0 < count <= n - start,
            "Bad episode metadata",
        )
        check(
            used.setdefault(origin, split) == split, "Source episode crossed partitions"
        )
        check(kind in ["success", "failure", "correction"], "Unclassified trajectory")
        stop = start + count
        check(
            kind != "correction" or r.get("approved") is True,
            "Correction requires independent confirmation",
        )
        if kind == "failure":
            y[start:stop, :3] = 99
        if val is not None:
            check(
                val.shape == (n,) and np.isin(val[start:stop], [0, 1]).all(),
                "Malformed validation partition",
            )
            check(
                split != "train" or not val[start:stop].any(),
                "Existing validation data in training",
            )
        for i in range(start, stop):
            check(
                frames.setdefault(int(idx[i]), split) == split,
                "Shared image index across partitions",
            )
            key = hashlib.sha256(x[i].tobytes() + v[idx[i]].tobytes()).digest()
            check(
                seen.setdefault(key, split) == split,
                "Duplicated sensor input across partitions",
            )
        counts[kind] = counts.get(kind, 0) + count
        splits[split].extend(range(start, stop))
        start = stop
    check(
        start == n and all(splits.values()), "Missing partition or unaccounted windows"
    )
    mask = y[:, :3] != 99
    check((mask == mask[:, 0, None]).all(), "Partial action mask")
    for a in splits.values():
        check(mask[a, 0].any(), "Missing scored actions in split")
    return (
        torch.tensor(x, dtype=torch.float32),
        torch.tensor(y, dtype=torch.float32),
        torch.from_numpy(v),
        torch.tensor(idx, dtype=torch.long),
        splits,
        counts,
    )


def fit(weights, pack, index, out, factory=None, epochs=4, lr=0.001):
    check(1 <= epochs <= 1000 and 0 < lr <= 0.1, "Invalid optimizer settings")
    torch.set_num_threads(1)
    torch.manual_seed(77)
    make = Mini
    if factory:
        spec = importlib.util.spec_from_file_location("trusted_system0", factory)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        make = module.S0
    sources = {
        k: sha(p)
        for k, p in dict(
            weights=weights,
            pack=pack,
            index=index,
            factory=factory or Path(__file__),
            trainer=Path(__file__),
        ).items()
    }
    x, y, v, idx, splits, kinds = dataset(pack, index)

    def load(p):
        m = make().cpu()
        m.load_state_dict(
            torch.load(p, map_location="cpu", weights_only=True), strict=True
        )
        return m.eval()

    model = load(weights)

    def run(m, b):
        pred = m(v[idx[b]], x[b])
        check(
            pred.shape == (len(b), 5) and torch.isfinite(pred).all(),
            "Expected finite five-channel output",
        )
        return pred, y[b]

    @torch.no_grad()
    def evaluate(m, b):
        pred = torch.cat([run(m, j)[0] for j in torch.tensor(b).split(32)])
        target = y[b]
        active = target[:, 0] != 99
        clip = RULES["residual_clip_mrad"]
        error = (
            pred[active, :3].clamp(-clip, clip) - target[active, :3].clamp(-clip, clip)
        ).abs()
        metrics = dict(action_windows=int(active.sum()), mae_mrad=float(error.mean()))
        for col, j, name in [(3, 3, "clearance"), (4, 5, "slip")]:
            mask = target[:, j + 1].bool()
            predicted = pred[mask, col] > RULES["hazard_logit_threshold"]
            metrics[name] = dict(
                n=int(mask.sum()),
                errors=int((predicted != target[mask, j].bool()).sum()),
            )
            if col == 3 and mask.any():
                metrics["mean_clearance_mm"] = float(
                    RULES["clearance_span_mm"]
                    * torch.sigmoid(pred[mask, col].clamp(-30, 30)).mean()
                )
        return metrics

    out.mkdir(parents=True, exist_ok=False)
    candidate = out / "candidate.pt"
    opt = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=0.02)
    train = torch.tensor(splits["train"])
    updates = 0
    for epoch in range(epochs):
        model.train()
        for b in train[torch.randperm(len(train))].split(32):
            pred, t = run(model, b)
            terms = []
            active = t[:, 0] != 99
            if active.any():
                terms.append(
                    (pred[active, :3] - t[active, :3].clamp(-3, 3)).abs().mean()
                )
            for col, j in [(3, 3), (4, 5)]:
                mask = t[:, j + 1].bool()
                if mask.any():
                    terms.append(
                        0.38
                        * nn.functional.binary_cross_entropy_with_logits(
                            pred[mask, col], t[mask, j]
                        )
                    )
            if not terms:
                continue
            opt.zero_grad()
            sum(terms).backward()
            nn.utils.clip_grad_norm_(model.parameters(), 1, error_if_nonfinite=True)
            opt.step()
            updates += 1
    check(updates > 0, "No updates")
    with candidate.open("xb") as handle:
        torch.save(model.state_dict(), handle)
    before, after = load(weights), load(candidate)
    check(
        sha(weights) == sources["weights"]
        and any(
            not torch.equal(v, after.state_dict()[k])
            for k, v in before.state_dict().items()
        ),
        "No weight change or base modified",
    )
    results = {}
    for k in ["history", "holdout"]:
        old, new = [evaluate(m, splits[k]) for m in (before, after)]
        results[k] = dict(
            before=old, after=new, delta_mae_mrad=new["mae_mrad"] - old["mae_mrad"]
        )
    report = dict(
        scope="Offline windows only. Closed-loop behavior unverified.",
        inputs=sources,
        candidate_sha256=sha(candidate),
        rules=RULES,
        torch=str(torch.__version__),
        seed=77,
        epochs=epochs,
        lr=lr,
        updates=updates,
        partitions={k: len(b) for k, b in splits.items()},
        windows=kinds,
        results=results,
    )
    write_json(out / "comparison.json", report)
    return report


def example(p):
    p.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng(31)
    rows = []
    xs = []
    ys = []
    for split in ["train", "history", "holdout"]:
        for kind in ["success", "failure", "correction"]:
            rows.append(
                dict(
                    origin=split + ("-A" if kind == "success" else "-B"),
                    split=split,
                    n=16,
                    kind=kind,
                    approved=kind == "correction",
                )
            )
            x = rng.normal(0, 0.1, (16, 9, 39)).astype("f")
            x[:, -1, 0] = rng.uniform(-1, 1, 16)
            y = np.zeros((16, 7), "f")
            y[:, 0] = x[:, -1, 0]
            y[:, 1] = -x[:, -1, 0]
            y[:, 2] = 0.5 * x[:, -1, 0]
            y[:, 3] = y[:, 5] = int(kind == "failure")
            y[:, 4] = y[:, 6] = 1
            if kind == "failure":
                y[:, :3] = 8
            xs.append(x)
            ys.append(y)
    np.savez_compressed(
        p / "windows.npz",
        x=np.concatenate(xs),
        y=np.concatenate(ys),
        view=np.zeros((len(rows), 10, 48, 64), "u1"),
        idx=np.repeat(np.arange(len(rows)), 16),
    )
    write_json(p / "episodes.json", rows)
    torch.save(Mini().state_dict(), p / "base.pt")
    return fit(
        p / "base.pt",
        p / "windows.npz",
        p / "episodes.json",
        p / "trial",
        epochs=20,
        lr=0.02,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("demo").add_argument("out", type=Path)
    t = sub.add_parser("fit")
    for key in ["weights", "pack", "index", "out"]:
        t.add_argument(key, type=Path)
    t.add_argument(
        "--factory", type=Path, required=True, help="Trusted local .py providing S0()"
    )
    t.add_argument("--epochs", type=int, default=4)
    t.add_argument("--lr", type=float, default=0.00012)
    a = vars(parser.parse_args())
    cmd = a.pop("cmd")
    print(json.dumps(example(a["out"]) if cmd == "demo" else fit(**a), indent=2))
