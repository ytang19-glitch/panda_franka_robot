# FR3 Robotic Surfacing — Experiment Records

**A progressive experimental study of Cartesian trajectory timing, whole-path joint margin and singularity conditioning.** The records document Panda/FR3 motion planning and Gazebo experiments, with industrial surfacing as the motivating application.

[Experiment overview](#experiment-overview) · [Experiment log](#experiment-log) · [Workflow](#from-reference-to-evidence) · [Evaluation protocol](#controlled-comparisons) · [Implementation and theory](#implementation-and-theory)

> **Scope:** This index summarizes recorded comparisons, not hardware validation. Several archived plots still need their source CSVs, run IDs and effective local configurations. Planned and measured results are kept distinct.

## Experiment overview

The three comparisons form a sequence: first establish the process timing, then select the robot posture, then investigate the effect of singularity-aware ranking.

| 01 — Process speed | 02 — Joint-limit margin | 03 — Singularity conditioning |
| :---: | :---: | :---: |
| [![TCP-speed timing schematic](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/figures/retiming_principle.svg)](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/README.md) | [![Multi-start IK candidate selection schematic](Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/figures/candidate_selection.svg)](Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md) | [![Jacobian conditioning schematic](Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/figures/jacobian_conditioning.svg)](Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/README.md) |
| **[TOTG vs. TCP-speed retiming](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/README.md)** | **[Single-start vs. multi-start IK](Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md)** | **[Singularity-aware selection](Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/README.md)** |
| Target: 10 mm/s working-pass speed | Target: maximize whole-path minimum joint margin | Target: improve conditioning while maintaining task constraints |

*The figures above are illustrative schematics, not recorded experimental results.*

### Study matrix

| Study | Controlled change | Main metrics | Evidence currently available / missing |
| --- | --- | --- | --- |
| **01 · Timing** | TOTG → TCP-speed retiming | TCP speed error, time in band, path duration | Linear, arc and raster plots; arc/raster retiming image identity unresolved |
| **02 · IK selection** | Single-start → multi-start IK with maximum minimum margin | Whole-path minimum joint margin, limiting joint and waypoint | Archived margin plots; paired CSVs missing |
| **03 · Singularity** | Multi-start: margin-only (B) vs. margin + singularity (E), with single-start A as context | Minimum singular value, maximum condition number, joint acceleration | A/B/E plots; local active ranking configuration and paired data missing |

### Comparison 01 — Path cases

| [Linear](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/Linear_test.md) | [Arc](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/Arc_test.md) | [Raster](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/raster_test.md) |
| :---: | :---: | :---: |
| ![Illustrative straight pass](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/figures/linear_trajectory.svg) | ![Illustrative curved pass](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/figures/arc_trajectory.svg) | ![Illustrative raster rows and connectors](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/figures/raster_trajectory.svg) |
| Straight working pass | Curved working pass | Working rows and connectors |

*Path geometry is illustrative; measured plots and provenance notes are in the linked case reports.*

## Experiment log

Exploratory tests and engineering diagnoses are kept here, separate from the main controlled comparisons.

| Record | Engineering question | Evidence status |
| --- | --- | --- |
| [Early baseline](Experiment%20log/First_try_baseline.md) | What did the early speed recordings show? | Two archived plots; run metadata missing |
| [2026-12-10 · Fixed-start cost ON/OFF](Experiment%20log/Cost_Function_On_Off_Fixed_Start_2026-12-10.md) | Why can worst-case metrics remain unchanged? | Similar visible minimum margins; plot assignments and paired singularity data unconfirmed |

## From reference to evidence

![Reference poses feed planning and retiming; planned scoring and execution feedback produce separate evidence](figures/experiment_pipeline.svg)

*Recording workflow schematic. The measured-data branch requires a separate logger; the tracker's cost CSV contains planned summary metrics.*

**Implementation note:** The checked-in [tracker](../../src/reference_tracker.cpp) logs `SCORING ONLY`: its cost weights evaluate an already generated path. Local multi-start selection and TCP-speed commands described in the reports need their own code revision and effective configuration.

---

## Controlled comparisons

- Keep the Cartesian reference, TCP transform, orientation, model, scene, controller, sampling and motion limits consistent within a pair.
- For timing tests, reuse the same pre-retiming joint path where possible and verify the final TCP geometry. For multi-start IK, allow the first **process joint configuration** to change at the same TCP pose; validate each approach from a common actual robot state.
- Define working regions before computing metrics. Separate approach, endpoint ramps and raster connectors; a global 0.1–0.9 window does not remove internal turns.
- Label planned and measured results separately. Log rejected candidates and timing failures, and repeat randomized searches with saved seeds.

## Common speed metrics

For joint state $q_k\in\mathbb R^7$ (rad), rate $\dot q_k$ (rad/s) and translational TCP Jacobian $J_v(q_k)\in\mathbb R^{3\times7}$ in a consistent frame:

$$
v_k=\lVert J_v(q_k)\dot q_k\rVert_2,\qquad
\mathrm{RMSE}_v=\sqrt{\sum_{k\in\mathcal W}w_k(v_k-v_{\mathrm{ref}})^2}.
$$

$$
P_\delta=100\sum_{k\in\mathcal W}w_k\,\mathbf1\{|v_k-v_{\mathrm{ref}}|\leq\delta\}.
$$

$\mathcal W$ is the declared working region and $\sum w_k=1$. Use equal weights for uniform time sampling or normalized interval durations with a stated integration rule for irregular sampling. Speed is in m/s; multiply by 1000 for mm/s. Planned states give planned speed; feedback states give a kinematic estimate of measured speed.

For these comparisons, $v_{\mathrm{ref}}=0.010$ m/s and the evaluation band is $\delta=0.0005$ m/s, equivalent to **9.5–10.5 mm/s**. This is an experimental tolerance. Also report mean, standard deviation, maximum speed error, duration and TCP position/orientation error; use the method-specific margin and singularity metrics in Records 2 and 3.

## Minimum reproducibility record

| Item | Save with each run |
| --- | --- |
| Identity | Date, run ID, simulation or hardware, source commit and local diff |
| Inputs | Reference geometry/frame, TCP, orientation, initial state, scene and effective parameters |
| Method | Exact commands, timing mode, IK seed/attempts, distinct starts, feasible paths and ranking objective |
| Evidence | Planned trajectory, measured CSV, execution log, process-region definition and plots |
| Outcome | Metrics with units, failures, baseline difference, interpretation and next test |

Start the measurement logger before execution and use the same unused run ID across related files. Mark unavailable evidence `N/A`; do not infer numerical improvement from screenshots alone. Existing attachment URLs are preserved for traceability; new illustrations use relative links and are labeled separately from experiment plots.

## Implementation and theory

| Topic | Link |
| --- | --- |
| Tracking and launch | [Reference tracker](../../src/reference_tracker.cpp) · [Tracking launch](../../launch/reference_tracking.launch.py) |
| Trajectory timing | [Retiming implementation](../../src/trajectory/time_parameterization.cpp) · [Timing protocol](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) |
| Joint margin | [Multi-IK theory](../Relevant%20theory/multi_ik_joint_margin/README.md) |
| Singularity | [Singularity metrics](../Relevant%20theory/Singularity/README.md) |
| Illustrations | [generate_figures.py](Examples/generate_figures.py) |

To regenerate the shared schematics, run `python3 Examples/generate_figures.py` from this folder.

Existing folder names and attachment URLs are retained to preserve links and experiment traceability.
