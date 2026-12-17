"""Run only the two public scripted fixtures in separate local working folders."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from research.n1_public.grip import run
from research.n1_public.judge import score
import mujoco

def verify():
    with TemporaryDirectory() as tmp:
        receipts = {k: run(Path(tmp) / k, k) for k in ("release", "hold")}
        results = {k: score(Path(tmp) / k, pin) for k, pin in receipts.items()}
    if results["release"]["passed"] or not results["hold"]["passed"]:
        raise ValueError("public regression no longer matches")
    return {"engine": mujoco.__version__, "results": results}

if __name__ == "__main__":
    print(json.dumps(verify(), indent=2))
