#!/usr/bin/env python3
"""Create the three dark illustrations requested for the joint-margin incident.

Run: python plot_fr3_ik_illustrations.py
Requires NumPy, Matplotlib, and SciPy. Writes PNG and SVG beside this script.
These are explanatory illustrations, not FR3 simulation results. Only the
0.23125247 rad first-point margin is taken from the reported experiment.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Ellipse, FancyBboxPatch
import numpy as np
from scipy.interpolate import CubicSpline


OUT = Path(__file__).resolve().parent
BG = "#080808"
PANEL = "#1B1B1B"
BORDER = "#3B3B3B"
TEXT = "#E6E6E6"
MUTED = "#AAAAAA"
LINK = "#7E8793"
JOINT = "#E2E7EC"
RED = "#EF5358"
AMBER = "#E0A52D"
GREEN = "#18B76A"
GRAY = "#9298A2"
LOCKED = 0.23125247

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 13,
    "text.color": TEXT,
    "axes.labelcolor": TEXT,
    "xtick.color": TEXT,
    "ytick.color": TEXT,
    "axes.edgecolor": "#888888",
    "svg.fonttype": "none",
    "svg.hashsalt": "fr3-user-reference-illustrations",
    "savefig.facecolor": BG,
})


def canvas(title, subtitle, size=(12, 7.6)):
    fig = plt.figure(figsize=size, facecolor=BG)
    fig.patches.append(FancyBboxPatch(
        (0.025, 0.035), 0.95, 0.93,
        boxstyle="round,pad=0.008,rounding_size=0.025",
        transform=fig.transFigure, facecolor=PANEL,
        edgecolor=BORDER, linewidth=0.85, zorder=-1,
    ))
    fig.text(0.055, 0.911, title, fontsize=21, weight="bold")
    fig.text(0.055, 0.864, subtitle, fontsize=11.7, color=MUTED)
    return fig


def save(fig, stem):
    fig.savefig(OUT / f"{stem}.png", dpi=150)
    fig.savefig(OUT / f"{stem}.svg", metadata={"Date": None})
    plt.close(fig)
    print(stem)


def circle_intersection(a, b, radius_a, radius_b):
    delta = b - a
    distance = np.linalg.norm(delta)
    assert abs(radius_a - radius_b) < distance < radius_a + radius_b
    along = (radius_a**2 - radius_b**2 + distance**2) / (2 * distance)
    height = np.sqrt(radius_a**2 - along**2)
    unit = delta / distance
    centre = a + along * unit
    normal = np.array([-unit[1], unit[0]])
    return max([centre + height * normal, centre - height * normal],
               key=lambda p: p[1])


def planar_posture(angle_1, angle_2):
    """Five-link redundant planar arm; last link is the fixed vertical tool."""
    lengths = np.array([0.40, 0.52, 0.48, 0.40, 0.28])
    base = np.zeros(2)
    first = lengths[0] * np.array([
        np.cos(np.deg2rad(angle_1)), np.sin(np.deg2rad(angle_1))])
    second = first + lengths[1] * np.array([
        np.cos(np.deg2rad(angle_2)), np.sin(np.deg2rad(angle_2))])
    wrist = np.array([0.42, 0.78])
    third = circle_intersection(second, wrist, lengths[2], lengths[3])
    tcp = np.array([0.42, 0.50])
    points = np.array([base, first, second, third, wrist, tcp])
    assert np.allclose(np.linalg.norm(np.diff(points, axis=0), axis=1), lengths)
    assert np.allclose(points[-1], [0.42, 0.50])
    assert np.isclose(np.arctan2(*(points[-1] - points[-2])[::-1]), -np.pi / 2)
    return points


def multiple_ik():
    fig = canvas("Multiple IK solutions for the same TCP pose",
                 "Different joint postures can realize the same tool position and orientation",
                 size=(12, 7.4))
    ax = fig.add_axes([0.055, 0.19, 0.89, 0.60], facecolor=PANEL)
    ax.set_aspect("equal")
    ax.set_xlim(-0.57, 3.96)
    ax.set_ylim(-0.09, 1.29)
    ax.axis("off")
    ax.axhline(0.50, xmin=0.025, xmax=0.98, color="#6A6A6A",
               linestyle=(0, (5, 5)), linewidth=1.6, alpha=0.75, zorder=0)
    for offset, label, color, angles in [
        (0.0, "A", RED, (120, 95)),
        (1.5, "B", AMBER, (95, 80)),
        (3.0, "C", GREEN, (45, 30)),
    ]:
        points = planar_posture(*angles) + np.array([offset, 0.0])
        ax.add_patch(FancyBboxPatch(
            (offset - 0.17, -0.075), 0.34, 0.075,
            boxstyle="round,pad=0,rounding_size=0.02",
            facecolor=LINK, edgecolor="none", zorder=1,
        ))
        ax.plot(points[:5, 0], points[:5, 1], color=LINK, linewidth=23,
                solid_capstyle="round", solid_joinstyle="round", zorder=2)
        x, y = points[-2]
        ax.plot([x, x], [y, 0.61], color=LINK, linewidth=13,
                solid_capstyle="round", zorder=2)
        ax.plot([x - 0.065, x + 0.065], [0.61, 0.61], color=LINK,
                linewidth=7, solid_capstyle="round", zorder=2)
        for side in [-1, 1]:
            ax.plot([x + side * 0.065] * 2, [0.61, 0.525], color=LINK,
                    linewidth=6, solid_capstyle="round", zorder=2)
        for joint in points[:5]:
            ax.add_patch(Circle(joint, 0.056, facecolor=JOINT,
                                edgecolor=color, linewidth=4.0, zorder=3))
        ax.add_patch(Circle(points[-1], 0.025, facecolor=color,
                            edgecolor="none", zorder=4))
        ax.text(offset + 0.18, -0.18, f"IK solution {label}", color=color,
                fontsize=21, ha="center", va="top", clip_on=False)
    fig.text(0.055, 0.093,
             "Same link lengths and TCP pose relative to each base; different joint angles.",
             fontsize=12.0, color=TEXT)
    fig.text(0.055, 0.062,
             "Planar schematic in translated frames, not computed FR3 configurations. Colors identify alternatives only.",
             fontsize=10.4, color=MUTED)
    save(fig, "fr3_multiple_start_ik")


def locked_waypoint():
    fig = canvas("A fixed first waypoint caps the path minimum",
                 "Illustrative curves; only the first value uses the reported experimental margin")
    ax = fig.add_axes([0.15, 0.235, 0.765, 0.535], facecolor=PANEL)
    knots = np.array([0, 11, 22, 33, 44, 56, 67, 78, 89, 100, 111])
    before_knots = np.array([
        LOCKED, 0.300, 0.366, 0.392, 0.371, 0.441,
        0.407, 0.479, 0.442, 0.473, 0.421,
    ])
    after_knots = np.array([
        LOCKED, 0.351, 0.460, 0.506, 0.488, 0.549,
        0.520, 0.569, 0.546, 0.583, 0.539,
    ])
    k = np.arange(112)
    before = np.interp(k, knots, before_knots)
    after = np.interp(k, knots, after_knots)
    assert before.min() == after.min() == LOCKED
    assert np.all(after[1:] > before[1:])
    ax.plot(k, before, color=GRAY, linewidth=3.6, linestyle=(0, (3, 2)),
            label="Before local optimization", zorder=2)
    ax.plot(k, after, color=GREEN, linewidth=3.8,
            label="After local optimization", zorder=3)
    ax.axhline(LOCKED, color=RED, linestyle=(0, (5, 4)), linewidth=1.7, zorder=1)
    ax.scatter([0], [LOCKED], color=RED, s=160, zorder=4, clip_on=False)
    ax.text(4.0, LOCKED + 0.020, f"Locked: {LOCKED:.8f} rad", color=RED,
            fontsize=16.4, weight="bold")
    ax.set(xlim=(0, 111), ylim=(0.20, 0.64),
           xticks=[0, 56, 111], yticks=[0.2, 0.3, 0.4, 0.5, 0.6])
    ax.set_xlabel("Waypoint index", fontsize=17, labelpad=14)
    ax.set_ylabel("Joint margin (rad)", fontsize=17, labelpad=15)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["bottom", "left"]].set_linewidth(1.5)
    ax.tick_params(length=0, labelsize=15, pad=10)
    ax.grid(axis="y", color="#383838", linestyle=(0, (4, 4)), linewidth=1.4)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left", frameon=False, labelcolor=TEXT, fontsize=11.4)
    fig.text(0.055, 0.101,
             "Later waypoints improve, but both whole-path minima remain 0.23125247 rad.",
             fontsize=12.3)
    fig.text(0.055, 0.064,
             "The 112-point profiles are illustrative and are not extracted from a measured FR3 CSV.",
             fontsize=10.8, color=MUTED)
    save(fig, "fr3_locked_first_waypoint")


def limited_search():
    fig = canvas("Local search can miss a better IK region",
                 "A restricted neighborhood may not reach a different redundant configuration")
    ax = fig.add_axes([0.15, 0.235, 0.765, 0.535], facecolor="#1B211D")
    x = np.array([0.035, 0.16, 0.28, 0.40, 0.55, 0.70, 0.82, 0.90, 0.965])
    y = np.array([0.16, 0.37, 0.30, 0.20, 0.28, 0.52, 0.73, 0.79, 0.57])
    curve = CubicSpline(x, y)
    samples = np.linspace(x[0], x[-1], 600)
    for centre, width, height, color in [
        ((0.205, 0.285), 0.37, 0.41, AMBER),
        ((0.790, 0.715), 0.38, 0.30, GREEN),
    ]:
        ax.add_patch(Ellipse(centre, width, height, facecolor=color,
                            edgecolor="none", alpha=0.10, zorder=1))
        ax.add_patch(Ellipse(centre, width, height, facecolor="none",
                            edgecolor=color, linestyle=(0, (5, 4)),
                            linewidth=1.8, zorder=2))
    ax.plot(samples, curve(samples), color="#A0A3A0", linewidth=4.0, zorder=3)
    for position, color in [(0.075, RED), (0.24, AMBER), (0.80, GREEN)]:
        ax.scatter(position, curve(position), color=color, s=190, zorder=4)
    ax.text(0.060, 0.083, "Initial IK", color=RED, fontsize=18)
    ax.text(0.082, 0.56, "Local search", color=AMBER, fontsize=20)
    ax.text(0.735, 0.91, "Better IK", color=GREEN, fontsize=20)
    ax.set(xlim=(0, 1.02), ylim=(0, 1.0), xticks=[], yticks=[])
    ax.set_xlabel("Redundant configuration space", fontsize=17, labelpad=20)
    ax.set_ylabel("Joint margin", fontsize=17, labelpad=21)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["bottom", "left"]].set_linewidth(1.5)
    fig.text(0.055, 0.101,
             "Multiple starting IK solutions can explore alternatives outside the local search region.",
             fontsize=12.0)
    fig.text(0.055, 0.064,
             "Conceptual landscape with arbitrary axes; it does not establish a better feasible FR3 solution.",
             fontsize=10.8, color=MUTED)
    save(fig, "fr3_local_search_limit")


if __name__ == "__main__":
    multiple_ik()
    locked_waypoint()
    limited_search()
    print("Verified equal planar link lengths, equal relative TCP poses, and equal locked minima.")
