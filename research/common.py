"""Shared helpers for the task-3 research prototypes (not used by the solver)."""
import json, math, os, glob
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRAIN = os.path.join(ROOT, "data", "raw", "train")


def load(idx_or_path):
    p = idx_or_path if isinstance(idx_or_path, str) else os.path.join(TRAIN, f"set_{idx_or_path:06d}.json")
    with open(p) as f:
        return json.load(f)


def poly_area(v):
    v = np.asarray(v, float)
    x, y = v[:, 0], v[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def piece_area(p):
    if "radius" in p:
        return math.pi * p["radius"] ** 2
    return abs(poly_area(p["vertices"]))


def set_area(d):
    return sum(piece_area(p) * p["quantity"] for p in d["pieces"])


def all_files():
    return sorted(glob.glob(os.path.join(TRAIN, "set_*.json")))
