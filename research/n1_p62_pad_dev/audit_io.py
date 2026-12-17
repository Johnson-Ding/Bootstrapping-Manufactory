"""Load the original model for independent, read-only diagnostics only."""
from pathlib import Path
import hashlib, json
import numpy as np
import mujoco as mj

ROOT=Path(__file__).resolve().parent

def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def load(root):
    path=root/'dependencies'/'Maker.mjb'
    if path.exists():
        if digest(path)!=json.loads((root/'dependencies'/'Maker.json').read_text())['compiled']:
            raise RuntimeError('model digest mismatch')
        return mj.MjModel.from_binary_path(str(path))
    from nail_model import load
    return load()

def output(out,path,name):
    dest=Path(out) if out else path
    dest.mkdir(parents=True,exist_ok=True)
    f=dest/name
    if f.exists():raise FileExistsError(f)
    return f
