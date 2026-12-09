#!/usr/bin/env python3
"""Render the FR3 incident explanation (NumPy + Matplotlib).

Run from any directory: python plot_fr3_joint_margin_cost.py
Writes SVG and PNG alongside this script. Panels B/D are synthetic examples;
the marker in C is the user-reported 0.23125247 rad minimum.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
import numpy as np


OUT = Path(__file__).resolve().parent
BLUE = "#2563EB"
TEAL = "#087F8C"
ORANGE = "#C46A14"
RED = "#C44343"
INK = "#17263C"
MUTED = "#526176"
GRID = "#E5EAF1"
DESIRED = 0.20
REPORTED = 0.23125247

plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "text.color": INK,
        "axes.labelcolor": MUTED,
        "xtick.color": MUTED,
        "ytick.color": MUTED,
        "axes.edgecolor": GRID,
        "svg.fonttype": "none",
        "svg.hashsalt": "fr3-joint-margin-incident",
    }
)


def penalty(distance):
    return np.maximum(0.0, 1.0 - np.asarray(distance) / DESIRED) ** 2


def card(fig, rect, letter, title, subtitle):
    x, y, w, h = rect
    fig.patches.append(
        FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.008,rounding_size=0.014",
            transform=fig.transFigure,
            facecolor="white", edgecolor=GRID, linewidth=1.0, zorder=-1,
        )
    )
    fig.text(x + 0.015, y + h - 0.036, letter, color=BLUE,
             weight="bold", fontsize=13, va="center")
    fig.text(x + 0.047, y + h - 0.036, title,
             weight="bold", fontsize=12.2, va="center")
    fig.text(x + 0.015, y + h - 0.069, subtitle, color=MUTED, fontsize=9.4)


def clean(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0, pad=6)


def render():
    fig = plt.figure(figsize=(14.4, 10.5), facecolor="#F5F7FB")
    fig.text(0.035, 0.954, "Why joint costs do not raise the minimum margin",
             fontsize=22, weight="bold")
    fig.text(0.035, 0.920,
             "FR3 incident  |  Four different reasons for the same unchanged metric",
             fontsize=11.5, color=MUTED)

    card(fig, (0.035, 0.515, 0.449, 0.365), "A", "The score comes after the path",
         "Checked-in tracker: no cost feedback to IK or path selection")
    card(fig, (0.516, 0.515, 0.449, 0.365), "B", "Small movement can stay near a limit",
         "Illustrative one-joint paths  |  Position limits: [0, 1] rad")
    card(fig, (0.035, 0.095, 0.449, 0.365), "C", "The penalty stops at 0.20 rad",
         "Checked-in penalty: max(0, 1 − d / 0.20)²")
    card(fig, (0.516, 0.095, 0.449, 0.365), "D", "Lower average cost; same worst point",
         "Illustrative one-joint paths  |  First point held fixed")

    # A: the code path has no scoring-to-planning feedback.
    ax = fig.add_axes([0.053, 0.615, 0.412, 0.15])
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    boxes = [
        (0.005, "PLAN", "Generate qₖ", "#EDF3FF", BLUE),
        (0.350, "RETIME", "Assign timing", "#EDF8F7", TEAL),
        (0.695, "SCORE", "Evaluate costs", "#FFF4E7", ORANGE),
    ]
    for x, title, detail, fill, color in boxes:
        ax.add_patch(FancyBboxPatch(
            (x, 0.29), 0.288, 0.58,
            boxstyle="round,pad=0.005,rounding_size=0.035",
            facecolor=fill, edgecolor=color, linewidth=1.1,
        ))
        ax.text(x + 0.144, 0.66, title, ha="center", va="center",
                weight="bold", color=color, fontsize=11)
        ax.text(x + 0.144, 0.45, detail, ha="center", va="center", fontsize=9.5)
    for start, end in [(0.302, 0.342), (0.647, 0.687)]:
        ax.add_patch(FancyArrowPatch(
            (start, 0.58), (end, 0.58), arrowstyle="-|>",
            mutation_scale=12, color=MUTED, linewidth=1.4,
        ))
    fig.text(0.066, 0.586, "Weights apply to the score",
             fontsize=12, color=ORANGE, weight="bold")
    fig.text(0.066, 0.553, "The generated joint positions receive no update.",
             fontsize=10.2, color=MUTED)

    # B: both paths have exactly the same step sizes and movement cost.
    k = np.arange(3)
    near = np.array([0.05, 0.10, 0.15])
    central = np.array([0.45, 0.50, 0.55])
    near_margin = np.minimum(near, 1.0 - near).min()
    central_margin = np.minimum(central, 1.0 - central).min()
    assert np.isclose(np.square(np.diff(near)).sum(), 0.005)
    assert np.isclose(np.square(np.diff(central)).sum(), 0.005)
    assert np.isclose(near_margin, 0.05) and np.isclose(central_margin, 0.45)
    ax = fig.add_axes([0.572, 0.599, 0.365, 0.174])
    clean(ax)
    ax.axhline(0.0, color=RED, ls="--", lw=1.2)
    ax.axhline(1.0, color=RED, ls="--", lw=1.2)
    ax.plot(k, central, "o-", color=TEAL, lw=2.3, label="Min margin 0.45 rad")
    ax.plot(k, near, "o-", color=ORANGE, lw=2.3, label="Min margin 0.05 rad")
    ax.set(xlim=(-0.13, 2.13), ylim=(-0.08, 1.08),
           xticks=[0, 1, 2], yticks=[0, 0.5, 1.0], ylabel="Joint position (rad)")
    ax.set_xticklabels(["P0", "P1", "P2"])
    ax.legend(loc="upper left", frameon=False, fontsize=9.1, handlelength=1.9)
    fig.text(0.547, 0.553, "Same steps: 0.05 rad  |  Same movement cost: 0.005",
             fontsize=10.2, color=MUTED)

    # C: exact source-code hinge penalty, with the reported minimum marked.
    distance = np.linspace(0.0, 0.40, 401)
    assert penalty(DESIRED) == 0.0 and penalty(REPORTED) == 0.0
    ax = fig.add_axes([0.092, 0.189, 0.365, 0.174])
    clean(ax)
    ax.axvspan(DESIRED, 0.40, color="#EDF8F7", zorder=0)
    ax.plot(distance, penalty(distance), color=BLUE, lw=2.5)
    ax.axvline(DESIRED, color=MUTED, ls="--", lw=1.0)
    ax.scatter([REPORTED], [0.0], color=ORANGE, s=53, zorder=5,
               edgecolor="white", linewidth=1.0)
    ax.annotate("Reported minimum\n0.23125247 rad",
                xy=(REPORTED, 0.0), xytext=(0.265, 0.37),
                color=ORANGE, fontsize=9.6,
                arrowprops={"arrowstyle": "->", "color": ORANGE, "lw": 1.2})
    ax.text(0.285, 0.84, "Zero penalty", color=TEAL,
            weight="bold", ha="center", fontsize=10.8)
    ax.set(xlim=(0, 0.40), ylim=(-0.09, 1.08),
           xticks=[0.0, 0.1, 0.2, 0.3, 0.4], yticks=[0, 0.5, 1.0],
           ylabel="Penalty (unitless)")
    ax.set_xlabel("Distance to nearer joint limit (rad)", labelpad=6)
    fig.text(0.066, 0.126, "At d ≥ 0.20 rad: weight × 0 = 0",
             fontsize=10.8, color=TEAL, weight="bold")

    # D: reduce the exact averaged penalty while holding the minimum fixed.
    baseline = np.array([0.10, 0.12, 0.16])
    candidate = np.array([0.10, 0.16, 0.19])
    before_cost = penalty(baseline).mean()
    after_cost = penalty(candidate).mean()
    assert np.isclose(before_cost, 0.1500) and np.isclose(after_cost, 0.0975)
    assert baseline.min() == candidate.min() == 0.10
    ax = fig.add_axes([0.572, 0.189, 0.365, 0.174])
    clean(ax)
    width = 0.31
    ax.bar(k - width / 2, baseline, width, color=BLUE, label="Baseline")
    ax.bar(k + width / 2, candidate, width, color=TEAL, label="Candidate")
    ax.axhline(0.10, color=ORANGE, ls="--", lw=1.6)
    ax.text(2.48, 0.104, "Minimum = 0.10", ha="right", color=ORANGE,
            fontsize=9.3, bbox={"facecolor": "white", "edgecolor": "none", "pad": 1.8})
    ax.set(ylim=(0, 0.235), xlim=(-0.52, 2.52),
           yticks=[0.0, 0.1, 0.2], xticks=[0, 1, 2], ylabel="Joint margin (rad)")
    ax.set_xticklabels(["P0 (fixed)", "P1", "P2"])
    ax.legend(loc="upper left", frameon=False, ncol=2, fontsize=9.1)
    fig.text(0.547, 0.126, "Mean penalty: 0.1500 → 0.0975  |  Minimum unchanged",
             fontsize=10.2, color=MUTED)

    fig.text(0.035, 0.047,
             "B/D are illustrative examples, not FR3 measurements. C assumes the runtime threshold is 0.20 rad.",
             color=MUTED, fontsize=9.4)
    fig.text(0.035, 0.025,
             "Target for an active optimizer: maximize the minimum margin while retaining pose, collision and timing constraints.",
             color=MUTED, fontsize=9.4)
    name = OUT / "fr3_joint_margin_cost_explanation"
    fig.savefig(name.with_suffix(".svg"), metadata={"Date": None})
    fig.savefig(name.with_suffix(".png"), dpi=140)
    plt.close(fig)
    print(f"Saved {name.with_suffix('.svg')}")
    print(f"Saved {name.with_suffix('.png')}")
    print(f"Verified examples: movement cost = 0.005; mean penalty {before_cost:.4f} -> {after_cost:.4f}")


if __name__ == "__main__":
    render()
