"""Plot all piece types of a set (one subplot) to a PNG. Usage: python plot_set.py IDX OUT.png"""
import sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from common import load
idx = int(sys.argv[1]); out = sys.argv[2]
d = load(idx)
fig, ax = plt.subplots(figsize=(14, 5))
x0 = 0
for p in d["pieces"]:
    v = np.asarray(p["vertices"], float); v = v - v.min(0); v[:, 0] += x0
    ax.fill(v[:, 0], v[:, 1], alpha=.4); ax.plot(*np.vstack([v, v[:1]]).T, lw=.6)
    ax.text(v[:, 0].mean(), -30, f'{p["id"]}x{p["quantity"]}\n{len(v)}v', fontsize=7, ha="center")
    x0 = v[:, 0].max() + 20
ax.set_aspect("equal"); ax.set_title(f"set {idx}")
fig.savefig(out, dpi=90, bbox_inches="tight")
