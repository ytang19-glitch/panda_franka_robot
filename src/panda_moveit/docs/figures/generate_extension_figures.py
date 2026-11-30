"""Regenerate the geometric figures used by Extend extra function.md.

Run: python3 generate_extension_figures.py
Requires: numpy, matplotlib. Figures are analytic illustrations, not robot logs.
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


OUT = Path(__file__).resolve().parent
BLUE, GREEN, ORANGE, GRAY = "#2563eb", "#059669", "#e87524", "#64748b"
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 10,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.labelcolor": "#334155", "text.color": "#0f172a",
    "svg.fonttype": "none", "savefig.facecolor": "white",
})


def save(fig, name):
    fig.savefig(OUT / f"{name}.svg", bbox_inches="tight")
    # PNG previews can be removed; the guide embeds the SVG originals.
    fig.savefig(OUT / f"{name}.png", bbox_inches="tight", dpi=135)
    plt.close(fig)


def flat(ax, title):
    ax.set_title(title, loc="left", fontweight="bold", fontsize=11)
    ax.set_xlabel("X offset (mm)")
    ax.set_ylabel("Y offset (mm)")
    ax.grid(alpha=.16)


fig = plt.figure(figsize=(12, 7.8), layout="constrained")
fig.suptitle("Reference path shapes: geometry before robot planning", fontsize=17,
             fontweight="bold")
u = np.linspace(0, 1, 100)
ax = fig.add_subplot(231)
flat(ax, "Linear | available now")
ax.plot(100*u, 40*u, color=BLUE, lw=2.4)
ax.scatter([0, 100], [0, 40], color=[GREEN, ORANGE], zorder=3)
ax = fig.add_subplot(232)
flat(ax, "Arc / circle | available now")
t = np.linspace(0, np.pi/2, 65)
ax.plot(50*np.cos(t), 50*np.sin(t), color=BLUE, lw=2.4)
ax.scatter([0], [0], marker="+", color=GRAY, s=70)
ax.text(3, 3, "center", color=GRAY)
ax.scatter([50], [0], color=GREEN, zorder=3)
ax.set_aspect("equal", adjustable="datalim")
ax = fig.add_subplot(233)
flat(ax, "Raster | existing, needs node branch")
xs, ys = [], []
for row in range(5):
    xs += [0, 100] if row % 2 == 0 else [100, 0]
    ys += [row*10, row*10]
ax.plot(xs, ys, color=BLUE, lw=2.4)
ax.scatter([xs[0], xs[-1]], [ys[0], ys[-1]], color=[GREEN, ORANGE], zorder=3)
ax = fig.add_subplot(234)
flat(ax, "Spline | existing, needs control points")
control = np.array([[0, 0], [25, 20], [55, -5], [100, 25]], float)
points = []
for i in range(len(control)-1):
    p0, p1 = control[max(0, i-1)], control[i]
    p2, p3 = control[i+1], control[min(i+2, len(control)-1)]
    tt = u[:, None]
    points.extend(.5*(2*p1 + (-p0+p2)*tt +
                     (2*p0-5*p1+4*p2-p3)*tt**2 +
                     (-p0+3*p1-3*p2+p3)*tt**3))
points = np.array(points)
ax.plot(points[:, 0], points[:, 1], color=BLUE, lw=2.4)
ax.scatter(control[:, 0], control[:, 1], color=ORANGE, zorder=3, label="control poses")
ax.legend(frameon=False, fontsize=9)
ax = fig.add_subplot(235)
flat(ax, "Sine | new-function tutorial")
ax.plot(100*u, 10*np.sin(4*np.pi*u), color=BLUE, lw=2.4)
ax.axhline(0, color=GRAY, ls="--", lw=.8)
ax.set_ylim(-15, 15)
ax = fig.add_subplot(236, projection="3d")
ax.set_title("Helix | future extension", loc="left", fontweight="bold", fontsize=11)
t = 4*np.pi*u
ax.plot(20*np.cos(t), 20*np.sin(t), 50*u, color=GRAY, lw=2.4)
ax.set_xlabel("X (mm)", labelpad=2)
ax.set_ylabel("Y (mm)", labelpad=2)
ax.set_zlabel("Z (mm)", labelpad=2)
ax.tick_params(labelsize=8)
save(fig, "reference_extension_shapes")

fig, (ax, side) = plt.subplots(1, 2, figsize=(12, 4.8), layout="constrained")
fig.suptitle("Raster example: 100 mm width, 40 mm height, fixed tool attitude",
             fontsize=16, fontweight="bold")
xs, ys = [], []
for row in range(5):
    x = np.linspace(207, 307, 21)
    if row % 2:
        x = x[::-1]
    if row:
        xs.append(x[0]); ys.append(150 + row*10 - 5)
    xs.extend(x); ys.extend(np.full(x.shape, 150+row*10))
ax.plot(xs, ys, color=BLUE, lw=1.6, marker=".", markersize=5)
ax.scatter([207], [150], color=GREEN, s=65, zorder=5)
ax.scatter([307], [190], color=ORANGE, s=65, zorder=5)
ax.text(209, 146, "start", color=GREEN)
ax.text(295, 194, "end", color=ORANGE)
ax.annotate("", xy=(307, 139), xytext=(207, 139),
            arrowprops={"arrowstyle": "<->", "color": GRAY})
ax.text(257, 135, "width = 100 mm", ha="center", color=GRAY)
ax.annotate("", xy=(320, 190), xytext=(320, 150),
            arrowprops={"arrowstyle": "<->", "color": GRAY})
ax.text(323, 170, "height\n40 mm", va="center", color=GRAY)
ax.annotate("10 mm rows", xy=(307, 165), xytext=(261, 165),
            color=GRAY, arrowprops={"arrowstyle": "-", "color": GRAY})
ax.annotate("5 mm samples", xy=(227, 180), xytext=(230, 184),
            color=GRAY, arrowprops={"arrowstyle": "-", "color": GRAY})
for row in range(5):
    a, b = (248, 264) if row % 2 == 0 else (264, 248)
    ax.annotate("", xy=(b, 150+10*row), xytext=(a, 150+10*row),
                arrowprops={"arrowstyle": "->", "color": BLUE, "lw": 2})
ax.set(xlabel="X in fr3_link0 (mm)", ylabel="Y in fr3_link0 (mm)",
       xlim=(197, 343), ylim=(130, 201))
ax.set_title("A. Top view: spacing along passes and between rows", loc="left")
ax.grid(alpha=.16)
side.set_title("B. Side view: tool orientation is a separate input", loc="left")
side.plot([197, 317], [200, 200], color=BLUE, lw=3)
for x in [220, 257, 294]:
    side.annotate("", xy=(x, 202), xytext=(x, 237),
                  arrowprops={"arrowstyle": "-|>", "color": ORANGE, "lw": 3})
side.text(257, 243, "tool +Z axes", color=ORANGE, ha="center")
side.text(257, 187, "path Z = 200 mm", color=BLUE, ha="center")
side.text(257, 168, "ROS quaternion (x, y, z, w) = (1, 0, 0, 0)\n180 degrees about reference X",
          ha="center", color=GRAY, fontsize=10)
side.set(xlabel="X in fr3_link0 (mm)", ylabel="Z in fr3_link0 (mm)",
         xlim=(197, 343), ylim=(157, 260))
side.grid(alpha=.16)
save(fig, "reference_extension_raster")

fig, axes = plt.subplots(1, 3, figsize=(13, 4.2), layout="constrained")
fig.suptitle("Waypoint spacing, motion timing and corners are different choices",
             fontsize=16, fontweight="bold")
ax = axes[0]
xx = np.linspace(0, 100, 21)
ax.scatter(xx, np.zeros_like(xx), color=BLUE, s=20)
ax.plot([0, 100], [0, 0], color=BLUE, alpha=.4)
ax.annotate("", xy=(45, .1), xytext=(40, .1),
            arrowprops={"arrowstyle": "<->", "color": GRAY})
ax.text(50, .25, "5 mm between poses", ha="center", color=GRAY)
ax.text(50, -.4, "Geometry only\n21 poses / 20 intervals", ha="center")
ax.set(xlabel="Distance along a straight pass (mm)", yticks=[], ylim=(-.7, .8))
ax.set_title("A. Generator", loc="left", fontweight="bold")
ax = axes[1]
tt = np.linspace(0, 2, 5)
ax.plot(tt, 10*tt, "o-", color=GREEN, lw=2)
ax.set(xlabel="Assigned time (s)", ylabel="Path distance (mm)", xlim=(-.1, 2.1))
ax.set_title("B. Desired timing example", loc="left", fontweight="bold")
ax.text(.08, .78, "10 mm/s gives\n0.5 s per 5 mm", transform=ax.transAxes,
        color=GREEN)
ax.text(.08, .12, "Not assigned by nav_msgs/Path", transform=ax.transAxes,
        color=GRAY, fontsize=9)
ax.grid(alpha=.16)
ax = axes[2]
ax.plot([0, 1, 1], [0, 0, 1], color=BLUE, lw=3)
ax.annotate("", xy=(.8, .06), xytext=(.4, .06),
            arrowprops={"arrowstyle": "->", "color": ORANGE, "lw": 2})
ax.annotate("", xy=(.94, .7), xytext=(.94, .3),
            arrowprops={"arrowstyle": "->", "color": ORANGE, "lw": 2})
ax.scatter([1], [0], color=ORANGE, s=50, zorder=4)
ax.text(.45, 1.08, "Direction changes at the vertex", ha="center", color=GRAY)
ax.text(.45, -.35, "Stop / slow down, or design a blend\nCheck allowed contour deviation", ha="center")
ax.set(xlim=(-.15, 1.15), ylim=(-.55, 1.35), xticks=[], yticks=[])
ax.set_title("C. Sharp raster corner", loc="left", fontweight="bold")
for spine in ax.spines.values():
    spine.set_visible(False)
save(fig, "reference_extension_sampling")
