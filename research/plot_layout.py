"""Plot a BLF prototype layout: python plot_layout.py IDX N ROTS ORDER PAIRS OUT.png"""
import sys, json, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from common import load
from blf_proto import Shapes, NFPCache, run_strip
idx, N = int(sys.argv[1]), int(sys.argv[2]); rots = json.loads(sys.argv[3]); order = sys.argv[4]; pairs = sys.argv[5] == "1"
out = sys.argv[6]
d = load(idx); sh = Shapes(d); nfp = NFPCache(sh)
lay = run_strip(sh, nfp, N, rots, order, pairs)
fig, ax = plt.subplots(figsize=(20, 5.5))
cm = plt.get_cmap("tab20")
for (t, r, X, Y), P in zip(lay.parts, lay.world_polys()):
    ax.fill(P[:, 0], P[:, 1], color=cm(t % 20), alpha=.8, lw=0)
ax.plot([0, 6000, 6000, 0, 0], [0, 0, 1500, 1500, 0], "k-", lw=.8)
ax.set_aspect("equal"); ax.set_xlim(-20, max(6020, lay.length() + 20)); ax.set_title(f"set {idx} N={N} len={lay.length():.0f} rots={rots} {order} pairs={pairs}")
fig.savefig(out, dpi=80, bbox_inches="tight")
