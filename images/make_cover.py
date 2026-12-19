"""dev.to cover image (1000x420 ratio, rendered at 2x). Run: python make_cover.py"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle, Wedge

BG, FG, MUTED = "#0f172a", "#e2e8f0", "#94a3b8"
GREEN, RED, BLUE, AMBER = "#22c55e", "#ef4444", "#38bdf8", "#f59e0b"
plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": FG})

fig = plt.figure(figsize=(10, 4.2), dpi=200, facecolor=BG)

# ---- left: robot + split cone -------------------------------------------
ax = fig.add_axes([0.0, 0.0, 0.36, 1.0])
ax.set_facecolor(BG)
ax.set_aspect("equal")
ax.set_xlim(-1.25, 1.25)
ax.set_ylim(-1.05, 1.25)
ax.axis("off")
R = 1.0
ax.add_patch(Circle((0, 0), R, fill=False, ec="#334155", lw=1.2, ls="--"))
for d in range(0, 360, 12):
    a = math.radians(d)
    ax.plot([0, R * math.cos(a)], [0, R * math.sin(a)], color="#1e293b", lw=0.8, zorder=0)
ax.add_patch(Wedge((0, 0), R, 90, 120, fc=GREEN, alpha=0.4, ec=GREEN, lw=2))
ax.add_patch(Wedge((0, 0), R, 60, 90, fc=RED, alpha=0.4, ec=RED, lw=2, hatch="//"))
ox, oy = 0.42 * math.cos(math.radians(85)), 0.42 * math.sin(math.radians(85))
ax.add_patch(Rectangle((ox - 0.07, oy - 0.05), 0.14, 0.1, fc=RED, ec="white", lw=1.5, zorder=5))
ax.text(0.33, 1.08, "blind spot\n5\u00b0 right", ha="left", va="center", fontsize=10,
        color=RED, weight="bold")
ax.add_patch(FancyBboxPatch((-0.13, -0.17), 0.26, 0.3, boxstyle="round,pad=0.02",
                            fc=BLUE, ec="white", lw=1.5, zorder=6))
ax.add_patch(Polygon([(-0.07, 0.06), (0.07, 0.06), (0, 0.16)], fc="white", zorder=7))

# ---- right: headline ------------------------------------------------------
fig.text(0.39, 0.80, "All 34 tests passed.", fontsize=27, weight="bold", color=FG)
fig.text(0.39, 0.63, "The robot still didn't see", fontsize=27, weight="bold", color=RED)
fig.text(0.39, 0.48, "the obstacle.", fontsize=27, weight="bold", color=RED)
fig.text(0.39, 0.30, "3 free AI models  \u00b7  1 ROS 2 lidar safety node", fontsize=14,
         color=MUTED)
for x, label, col in [(0.39, "\u2713 Hy4 Flash", GREEN),
                      (0.535, "\u2713 Muse Ember 1.1", GREEN),
                      (0.735, "\u2713/\u2717 DeepSeek V4.1 Flash", AMBER)]:
    fig.text(x, 0.14, label, fontsize=11, color=col, weight="bold")

out = Path(__file__).parent / "devto_cover.png"
fig.savefig(out, facecolor=BG)
print("wrote", out)
