"""Generate the README / social images. Run: python images/make_images.py"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle, Wedge, Circle, Polygon

OUT = Path(__file__).parent
BG = "#0f172a"        # slate-900
PANEL = "#1e293b"     # slate-800
FG = "#e2e8f0"        # slate-200
MUTED = "#94a3b8"     # slate-400
GREEN = "#22c55e"
RED = "#ef4444"
AMBER = "#f59e0b"
BLUE = "#38bdf8"
plt.rcParams.update({"font.family": "DejaVu Sans", "text.color": FG})


# --------------------------------------------------------------------------
# 1. Lidar diagram: why a 0..2*pi scan broke the index-clipping cone logic
# --------------------------------------------------------------------------
def lidar_diagram():
    fig = plt.figure(figsize=(16, 9), dpi=120, facecolor=BG)
    fig.text(0.04, 0.93, "The blind spot 34 passing tests missed",
             fontsize=30, weight="bold", color=FG)
    fig.text(0.04, 0.885,
             "Lidars that report angles 0 to 2\u03c0 split the front cone across BOTH ends "
             "of the scan array",
             fontsize=17, color=MUTED)

    # ---- left: top view of the robot --------------------------------------
    ax = fig.add_axes([0.02, 0.06, 0.46, 0.78])
    ax.set_facecolor(BG)
    ax.set_aspect("equal")
    ax.set_xlim(-1.45, 1.45)
    ax.set_ylim(-1.25, 1.35)
    ax.axis("off")

    R = 1.05
    ax.add_patch(Circle((0, 0), R, fill=False, ec="#334155", lw=1.5, ls="--"))
    # Robot forward = +y on screen; ROS angle 0 = forward, +CCW (left).
    def pt(angle_deg, r):
        a = math.radians(angle_deg + 90)
        return r * math.cos(a), r * math.sin(a)

    # cone halves (matplotlib Wedge angles are screen angles, 0 = +x)
    ax.add_patch(Wedge((0, 0), R, 90, 120, fc=GREEN, alpha=0.35, ec=GREEN, lw=2))
    ax.add_patch(Wedge((0, 0), R, 60, 90, fc=RED, alpha=0.35, ec=RED, lw=2, hatch="//"))
    # beams every 10 deg
    for d in range(0, 360, 10):
        x, y = pt(d, R)
        ax.plot([0, x], [0, y], color="#334155", lw=0.6, zorder=0)
    # angle labels
    for d, lab in [(0, "0\u00b0  (start of array)\n360\u00b0 (end of array)"),
                   (90, "90\u00b0"), (180, "180\u00b0"), (270, "270\u00b0")]:
        x, y = pt(d, R + 0.13)
        ax.text(x, y, lab, ha="center", va="center", fontsize=12, color=MUTED)
    x, y = pt(15, R * 0.78)
    ax.text(x, y, "0\u201330\u00b0\nseen", ha="center", va="center", fontsize=12,
            color=GREEN, weight="bold")
    x, y = pt(-15, R * 0.78)
    ax.text(x, y, "330\u2013\n360\u00b0\nMISSED", ha="center", va="center", fontsize=12,
            color=RED, weight="bold")

    # obstacle at 355 deg (5 deg right), 0.45 of radius
    ox, oy = pt(-5, 0.42)
    ax.add_patch(Rectangle((ox - 0.07, oy - 0.05), 0.14, 0.1, fc=RED, ec="white", lw=1.5,
                           zorder=5))
    ax.annotate("obstacle at 355\u00b0\n(5\u00b0 right, 0.3 m)", xy=(ox + 0.07, oy),
                xytext=(0.55, 0.62), fontsize=13, color=FG,
                arrowprops=dict(arrowstyle="->", color=FG, lw=1.5))

    # robot
    ax.add_patch(FancyBboxPatch((-0.13, -0.17), 0.26, 0.3,
                                boxstyle="round,pad=0.02", fc=BLUE, ec="white", lw=1.5,
                                zorder=6))
    ax.add_patch(Polygon([(-0.07, 0.06), (0.07, 0.06), (0, 0.16)], fc="white", zorder=7))
    ax.text(0, -0.32, "robot (forward = up)", ha="center", fontsize=12, color=MUTED)
    ax.text(-1.4, -1.2, "Front cone = \u00b130\u00b0", fontsize=13, color=FG)

    # ---- right: the scan array, buggy vs fixed ----------------------------
    ax2 = fig.add_axes([0.52, 0.06, 0.45, 0.78])
    ax2.set_facecolor(BG)
    ax2.set_xlim(-30, 400)
    ax2.set_ylim(0, 10)
    ax2.axis("off")

    def array_bar(y, title, seen, missed, verdict, vcolor):
        ax2.text(0, y + 1.35, title, fontsize=16, weight="bold", color=FG)
        ax2.add_patch(Rectangle((0, y), 360, 0.8, fc=PANEL, ec="#475569"))
        for a, b in seen:
            ax2.add_patch(Rectangle((a, y), b - a, 0.8, fc=GREEN, alpha=0.8))
        for a, b in missed:
            ax2.add_patch(Rectangle((a, y), b - a, 0.8, fc=RED, alpha=0.6, hatch="//",
                                    ec=RED))
        ax2.plot([355, 355], [y - 0.15, y + 0.95], color="white", lw=2.5)
        for t in (0, 90, 180, 270, 360):
            ax2.text(t, y - 0.45, f"{t}\u00b0", ha="center", fontsize=10, color=MUTED)
        ax2.text(368, y + 0.4, verdict, fontsize=15, va="center", color=vcolor,
                 weight="bold")

    ax2.text(0, 9.3, "scan.ranges[ ]   index = angle (1\u00b0 per beam)", fontsize=14,
             color=MUTED)
    ax2.plot([0, 0], [8.55, 8.95], color="white", lw=2.5)
    ax2.text(8, 8.75, "= obstacle at 355\u00b0", fontsize=13, color=FG, va="center")
    array_bar(6.2, "Buggy: clip cone [-30\u00b0, +30\u00b0] to scan range [0\u00b0, 360\u00b0]",
              seen=[(0, 30)], missed=[(330, 360)], verdict="DRIVES\nON", vcolor=RED)
    array_bar(2.6, "Fixed: wrap each beam angle to [-180\u00b0, 180\u00b0], then test",
              seen=[(0, 30), (330, 360)], missed=[], verdict="STOPS", vcolor=GREEN)
    ax2.text(0, 0.9, "angle   = wrap(angle_min + i * angle_increment)\n"
             "in_cone = abs(angle) <= 30\u00b0",
             fontsize=13, family="DejaVu Sans Mono", color=BLUE, va="center")

    fig.text(0.04, 0.02,
             "Found by an independent black-box test with a 0\u20132\u03c0 LaserScan. "
             "ROS 2 Jazzy, simulated scans.",
             fontsize=12, color=MUTED)
    fig.savefig(OUT / "lidar_bug.png", facecolor=BG)
    plt.close(fig)


# --------------------------------------------------------------------------
# 2. Results table
# --------------------------------------------------------------------------
def results_table():
    cols = ["Model (OpenCode, free)", "Own\ntests", "Spec\nchecks", "Hidden lidar\nedge cases",
            "Runtime\nparams", "Python\nlines", "Data terms\n(OpenCode docs)"]
    rows = [
        ["Hy4 Flash", "20/20", "12/12", "6/6", "4/4", "412", "Zero retention,\nno training"],
        ["Muse Ember 1.1", "29/29", "12/12", "6/6", "4/4", "539", "No training,\n30-day retention"],
        ["DeepSeek V4.1 Flash \u2013 run 2", "55/55", "12/12", "6/6", "4/4", "1,245",
         "Zero retention,\nno training"],
        ["DeepSeek V4.1 Flash \u2013 run 1", "34/34", "9/9*", "5/6", "\u2013", "\u2013",
         "Zero retention,\nno training"],
    ]
    colx = [0.035, 0.335, 0.425, 0.52, 0.645, 0.735, 0.83]
    fig = plt.figure(figsize=(16, 9), dpi=120, facecolor=BG)
    fig.text(0.035, 0.915, "3 free LLMs, 1 ROS 2 safety node", fontsize=32, weight="bold")
    fig.text(0.035, 0.865,
             "Same prompt, built and tested on ROS 2 Jazzy. Scored by an independent "
             "black-box test, Dec 2026.",
             fontsize=16, color=MUTED)

    top, rh = 0.78, 0.135
    for x, c in zip(colx, cols):
        fig.text(x, top, c, fontsize=14, color=MUTED, weight="bold", va="center")
    fig.add_artist(plt.Line2D([0.03, 0.97], [top - 0.05, top - 0.05], color="#475569", lw=1.5,
                              transform=fig.transFigure))

    def colour(cell, j):
        if j in (1, 2, 3, 4) and "/" in cell:
            a, b = cell.rstrip("*").split("/")
            return GREEN if a == b else RED
        return FG

    for i, row in enumerate(rows):
        y = top - 0.05 - rh * (i + 0.5)
        if i % 2 == 0:
            fig.add_artist(Rectangle((0.03, y - rh / 2), 0.94, rh, fc=PANEL, ec="none",
                                     transform=fig.transFigure, zorder=0))
        for j, (x, cell) in enumerate(zip(colx, row)):
            fs = 13 if j == 6 else 17
            w = "bold" if j == 0 else "normal"
            fig.text(x, y, cell, fontsize=fs, va="center", color=colour(cell, j), weight=w)
        if i == 3:
            fig.text(colx[3] + 0.04, y, "missed obstacle\nat 355\u00b0", fontsize=11,
                     color=RED, va="center")

    fig.text(0.035, 0.105,
             "* Run 1 was checked with an earlier 9-check version of the harness before being "
             "extended (REP-117 hardening), so its spec score is not directly comparable.",
             fontsize=12, color=MUTED)
    fig.text(0.035, 0.07,
             "\u2013 = not independently measured. Own-test counts differ (each model wrote its "
             "own suite). One run per model (DeepSeek: 2). Simulated scans, no hardware.",
             fontsize=12, color=MUTED)
    fig.text(0.035, 0.035,
             "Takeaway: all passed the spec. A realistic lidar format exposed a blind spot "
             "in one run that its own 34 tests never tried.",
             fontsize=14, color=AMBER, weight="bold")
    fig.savefig(OUT / "results_table.png", facecolor=BG)
    plt.close(fig)


if __name__ == "__main__":
    lidar_diagram()
    results_table()
    print("wrote", OUT / "lidar_bug.png", "and", OUT / "results_table.png")
