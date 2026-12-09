#!/usr/bin/env python3
"""Reproduce the four original singularity figures; all numerical data are synthetic."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
import numpy as np

BLUE = "#215b9b"
TEAL = "#008577"
ORANGE = "#c56b1a"
RED = "#b63c39"
INK = "#203348"
GRAY = "#687889"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "text.color": INK,
    "axes.labelcolor": INK,
    "axes.titlecolor": INK,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.edgecolor": "#a5b2bd",
    "grid.color": "#dce4e9",
    "grid.alpha": 0.65,
    "svg.fonttype": "none",
    "svg.hashsalt": "fr3-singularity-theory",
})


def save(figure, name, destination, preview_dir):
    figure.savefig(destination / f"{name}.svg", facecolor="white",
                   metadata={"Date": None, "Creator": "AI-authored reproducible technical illustration"})
    if preview_dir:
        figure.savefig(preview_dir / f"{name}.png", dpi=170, facecolor="white")
    plt.close(figure)


def planar_jacobian(q1, q2):
    """Position Jacobian for a 2R arm with both link lengths equal to 1 m."""
    return np.array([
        [-np.sin(q1) - np.sin(q1 + q2), -np.sin(q1 + q2)],
        [np.cos(q1) + np.cos(q1 + q2), np.cos(q1 + q2)],
    ])


def rank_loss_figure():
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.7))
    fig.suptitle("Rank loss removes an instantaneous TCP motion direction", fontsize=17, y=.97)
    phase = np.linspace(0, 2*np.pi, 500)
    unit_circle = np.vstack((np.cos(phase), np.sin(phase)))
    for column, (q1, q2, title) in enumerate([
            (0, np.pi/2, "Bent arm: two independent directions"),
            (0, 0, "Extended arm: one direction is lost")]):
        ax = axes[0, column]
        elbow = np.array([np.cos(q1), np.sin(q1)])
        tip = elbow + np.array([np.cos(q1 + q2), np.sin(q1 + q2)])
        points = np.vstack((np.zeros(2), elbow, tip))
        ax.plot(points[:, 0], points[:, 1], "-o", lw=9, ms=10,
                color=BLUE, markerfacecolor="white", markeredgewidth=2, zorder=3)
        ax.scatter(*tip, s=100, color=TEAL, zorder=4)
        ax.text(tip[0] + .10, tip[1] + .12, "TCP", color=TEAL, weight="bold")
        ax.text(.05, -.26, "base", color=GRAY)
        ax.set_title(title, fontsize=12, pad=14)
        ax.set(xlim=(-.4, 2.85), ylim=(-.4, 1.8), xlabel="x (m)", ylabel="y (m)")
        ax.set_aspect("equal")
        ax.grid(True)
        jacobian = planar_jacobian(q1, q2)
        for index, color in [(0, TEAL), (1, ORANGE)]:
            # Each arrow is a Jacobian column scaled by the same 0.35 rad/s.
            end = tip + .35 * jacobian[:, index]
            ax.annotate("", xy=end, xytext=tip,
                        arrowprops={"arrowstyle": "->", "color": color, "lw": 2.5}, zorder=5)
        if column == 0:
            ax.text(.04, 1.62, "Column 1 and column 2 span the plane", fontsize=10, color=GRAY)
        else:
            ax.text(.04, 1.62, "Both Jacobian columns point vertically", fontsize=10, color=GRAY)
            ax.annotate("", xy=(2.65, 0), xytext=(2.1, 0),
                        arrowprops={"arrowstyle": "->", "color": RED, "lw": 2, "ls": "--"})
            ax.text(2.0, -.30, "blocked to first order", ha="center", fontsize=9, color=RED)

        velocity_ax = axes[1, column]
        ellipse = jacobian @ unit_circle
        velocity_ax.plot(ellipse[0], ellipse[1], color=TEAL if column == 0 else RED, lw=3)
        velocity_ax.fill(ellipse[0], ellipse[1], color=TEAL, alpha=.10)
        velocity_ax.axhline(0, color=GRAY, lw=.7)
        velocity_ax.axvline(0, color=GRAY, lw=.7)
        velocity_ax.set_aspect("equal")
        velocity_ax.set(xlim=(-2.5, 2.5), ylim=(-2.5, 2.5),
                        xlabel=r"$v_x$ (m/s)", ylabel=r"$v_y$ (m/s)")
        singular = np.linalg.svd(jacobian, compute_uv=False)
        velocity_ax.set_title(
            f"TCP velocity set: rank {np.linalg.matrix_rank(jacobian)}, "
            + r"$\sigma_{\min}$" + f" = {singular[-1]:.3f}", fontsize=11)
        velocity_ax.grid(True)
    fig.text(.5, .026,
             "Exact 2R position-only example; velocity boundary for a 1 rad/s joint-rate norm. "
             "Not FR3 geometry or measured data.", ha="center", fontsize=10, color=GRAY)
    fig.subplots_adjust(top=.88, bottom=.12, wspace=.24, hspace=.43)
    return fig


def comparison_figure():
    fig, axes = plt.subplots(1, 3, figsize=(12.4, 4.2))
    fig.suptitle("Condition number describes shape; minimum singular value also captures scale",
                 fontsize=15, y=.95)
    theta = np.linspace(0, 2*np.pi, 600)
    cases = [(1, .2, "A", BLUE), (1, .02, "B", ORANGE), (.1, .02, "C", TEAL)]
    for ax, (smax, smin, name, color) in zip(axes, cases):
        ax.plot(smax*np.cos(theta), smin*np.sin(theta), color=color, lw=3)
        ax.fill(smax*np.cos(theta), smin*np.sin(theta), color=color, alpha=.12)
        ax.axhline(0, color=GRAY, lw=.7)
        ax.axvline(0, color=GRAY, lw=.7)
        ax.set(xlim=(-1.15, 1.15), ylim=(-.32, .32), xlabel="task velocity axis 1")
        ax.set_aspect("equal")
        ax.set_title(f"{name}: semiaxes {smax:g} and {smin:g}", fontsize=12, pad=18)
        ax.set_yticks([-.2, 0, .2])
        ax.grid(True)
        ax.text(.5, -.55,
                rf"$\kappa_2={smax/smin:g}$" + "\n"
                + rf"$1/\sigma_{{\min}}={1/smin:g}$",
                transform=ax.transAxes, ha="center", va="top", fontsize=13, color=color)
    axes[0].set_ylabel("task velocity axis 2")
    fig.text(.5, .045,
             "All axes use the same scale. Synthetic 2D maps of a unit joint-rate ball; "
             "not FR3 configurations.", ha="center", fontsize=10, color=GRAY)
    fig.subplots_adjust(top=.78, bottom=.36, left=.07, right=.98, wspace=.30)
    return fig


def pipeline_figure():
    fig, ax = plt.subplots(figsize=(13.8, 6.4))
    ax.set(xlim=(0, 14.2), ylim=(0, 6.6))
    ax.axis("off")
    fig.suptitle("Existing tracker: planned-path evaluation and proposed optimization feedback",
                 fontsize=16, y=.97)

    def box(x, y, title, detail, color=BLUE, dashed=False):
        ax.add_patch(FancyBboxPatch((x, y), 2.8, 1.18,
                     boxstyle="round,pad=0.05,rounding_size=0.10",
                     facecolor="#f4f8fb" if not dashed else "#fff7ed", edgecolor=color,
                     linewidth=1.5, linestyle="--" if dashed else "-"))
        ax.text(x + 1.4, y + .88, title, ha="center", va="center", fontsize=10,
                weight="bold", color=color)
        ax.text(x + 1.4, y + .40, detail, ha="center", va="center", fontsize=9.2,
                linespacing=1.6)

    def arrow(start, end, color=BLUE, dashed=False, connection="arc3"):
        ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>", mutation_scale=13,
                     lw=1.6, color=color, linestyle="--" if dashed else "-",
                     connectionstyle=connection))

    xs = [.3, 3.85, 7.4, 10.95]
    top_y, bottom_y = 4.45, 1.65
    box(xs[0], top_y, "Process trajectory", "planProcess() + retiming\nplanned q[k]; approach excluded")
    box(xs[1], top_y, "TCP geometric Jacobian", "RobotState update()\ngetJacobian(TCP link, zero offset)")
    box(xs[2], top_y, "Characteristic-length scaling", "jac.bottomRows(3) *= L\nL = 0.30 m; matrix is 6 x 7")
    box(xs[3], top_y, "Singular value decomposition", "jacobianMetrics()\nEigen::JacobiSVD; six values")
    for left, right in zip(xs[:-1], xs[1:]):
        arrow((left + 2.85, top_y + .59), (right - .08, top_y + .59))

    box(xs[3], bottom_y, "Singularity penalty", "threshold or reciprocal mode\nmean over process waypoints", TEAL)
    box(xs[2], bottom_y, "Geometry diagnostics", "min_sigma; max_condition\nmin_manipulability", TEAL)
    box(xs[1], bottom_y, "scoreProcess(): output", "console + one CSV summary\npenalty contributes to total score", TEAL)
    box(xs[0], bottom_y, "PROPOSED: candidate selection", "rank feasible full IK paths\nmaximize their minimum sigma", ORANGE, True)
    arrow((xs[3] + 1.4, top_y - .05), (xs[3] + 1.4, bottom_y + 1.25), TEAL)
    arrow((xs[3] + .5, top_y - .05), (xs[2] + 1.4, bottom_y + 1.25), TEAL)
    arrow((xs[2] - .06, bottom_y + .59), (xs[1] + 2.9, bottom_y + .59), TEAL)
    # Route penalty output below the diagnostics to avoid implying it changes them.
    ax.plot([xs[3] + 1.4, xs[3] + 1.4, xs[1] + 1.4],
            [bottom_y - .05, .83, .83], color=TEAL, lw=1.6)
    arrow((xs[1] + 1.4, .83), (xs[1] + 1.4, bottom_y - .06), TEAL)
    ax.text(9.35, .51, "penalty and diagnostics are separate outputs", fontsize=9,
            color=TEAL, ha="center")
    arrow((xs[1] - .08, bottom_y + .59), (xs[0] + 2.9, bottom_y + .59), ORANGE, True)
    arrow((xs[0] + 1.4, bottom_y + 1.25), (xs[0] + 1.4, top_y - .06), ORANGE, True)
    ax.text(1.7, 3.67, "feedback not connected", color=ORANGE, fontsize=9, ha="center")
    ax.text(7.1, 6.15, "Solid: verified source behavior     Dashed: proposed extension", ha="center",
            fontsize=11, color=GRAY)
    fig.text(.5, .045, "SCORING ONLY: changing a weight does not modify an identical joint path. "
             "The CSV is not measured-state feedback.", ha="center", fontsize=11, color=INK)
    fig.subplots_adjust(left=.015, right=.99, top=.89, bottom=.09)
    return fig


def bottleneck_figure():
    progress = np.linspace(0, 1, 101)
    a = .05 + .06*np.sin(np.pi*progress)**2
    b = a + .03*np.sin(np.pi*progress)**2
    desired = .10
    margin_a = np.maximum(0, 1 - a/desired)**2
    margin_b = np.maximum(0, 1 - b/desired)**2
    # Spectra [1, .8, .6, .4, .3, profile[k]] define each synthetic 6x7 map.
    fig, axes = plt.subplots(3, 1, figsize=(11.5, 8.0), sharex=True)
    fig.suptitle("Lower average penalty can leave the weakest configuration unchanged", fontsize=16, y=.96)
    labels = [r"$\sigma_{\min}$ (scaled units)", r"$\kappa_2=1/\sigma_{\min}$", "threshold penalty"]
    values = [(a, b), (1/a, 1/b), (margin_a, margin_b)]
    for ax, (va, vb), label in zip(axes, values, labels):
        ax.plot(progress, va, lw=2.6, color=BLUE, label="Path A")
        ax.plot(progress, vb, lw=2.6, color=TEAL, label="Path B")
        ax.scatter([0, 1], [va[0], va[-1]], color=ORANGE, s=30, zorder=4)
        ax.set_ylabel(label)
        ax.grid(True)
        ax.margins(x=.015)
    axes[0].axhline(desired, color=GRAY, ls="--", lw=1.2,
                    label=r"target $\sigma_{\mathrm{des}}=0.10$")
    axes[0].legend(ncol=3, loc="upper center", fontsize=10, frameon=False)
    axes[0].set_ylim(.035, .17)
    axes[1].set_ylim(6, 22.5)
    axes[2].set_ylim(-.015, .29)
    axes[2].set_xlabel("Normalized process path progress")
    fig.text(.5, .074,
             f"Mean penalty: A = {margin_a.mean():.4f}, B = {margin_b.mean():.4f}"
             + r"     Both paths: min $\sigma$ = 0.05, max $\kappa_2$ = 20",
             ha="center", fontsize=11)
    fig.text(.5, .029,
             "Synthetic 6x7 maps, fixed endpoint bottlenecks and identical uniform sampling; "
             "not Gazebo results.", ha="center", color=GRAY, fontsize=10)
    fig.subplots_adjust(top=.89, bottom=.16, left=.12, right=.97, hspace=.15)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preview-dir", type=Path, help="Also save PNGs for visual review")
    args = parser.parse_args()
    destination = Path(__file__).resolve().parents[1] / "figures"
    destination.mkdir(parents=True, exist_ok=True)
    if args.preview_dir:
        args.preview_dir.mkdir(parents=True, exist_ok=True)
    for name, builder in [
            ("01_rank_loss_geometry", rank_loss_figure),
            ("02_metric_comparison", comparison_figure),
            ("03_metric_pipeline", pipeline_figure),
            ("04_path_bottleneck", bottleneck_figure)]:
        save(builder(), name, destination, args.preview_dir)
        print(f"Generated {name}.svg")


if __name__ == "__main__":
    main()
