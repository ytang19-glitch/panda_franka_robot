# Experiment Records

These records compare **trajectory timing, joint-limit margin and singularity conditioning** for Panda/FR3 motion. Each report connects a controlled change to its planned diagnostics and execution evidence.

| Record | Question | Evidence currently available |
| --- | --- | --- |
| [Initial baseline](First_try_baseline.md) | What did the early speed recordings show? | Two archived plots; run metadata missing |
| [1 · TOTG vs. TCP-speed retiming](Frist%20comparision_TOTG%20and%20TCP%20speed%20retiming/README.md) | Does process-speed timing improve working-pass speed? | Linear, arc and raster plots; arc/raster retiming identity unresolved |
| [2 · Single-start vs. multi-start IK](Second_comparison_Single_IK_vs_Multi_IK_Joint_Margin/README.md) | Does whole-path selection increase minimum joint margin? | Two archived margin plots; paired CSVs missing |
| [3 · Singularity-aware selection](Third%20Multi-start%20IK%20%2B%20Singularity-aware%20Trajectory%20Selection/README.md) | What changes when singularity cost is added to multi-start selection? | A/B/E condition-number plots; local ranking configuration missing |
| [2026-12-10 · Cost on/off](Experiment%20log/Cost_Function_On_Off_Fixed_Start_2026-12-10.md) | Why can worst-case metrics remain unchanged? | Similar visible minimum margins; plot assignments and paired singularity data unconfirmed |

## From reference to evidence

![Reference poses feed planning and retiming; planned scoring and execution feedback produce separate evidence](figures/experiment_pipeline.svg)

*Figure 1. AI-authored vector schematic of the recording workflow. The measured-data branch requires a separate logger; the tracker's cost CSV contains planned summary metrics.*

The checked-in [tracker](../../src/reference_tracker.cpp) logs `SCORING ONLY`: its cost weights evaluate an already generated path. Local multi-start selection and TCP-speed commands described in the reports need their own code revision and effective configuration.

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

**Implementation and theory:** [Tracking launch](../../launch/reference_tracking.launch.py) · [Retiming](../../src/trajectory/time_parameterization.cpp) · [Timing protocol](../Experiment/Trajectory%20Time%20Parameterization_two%20method.md) · [Multi-IK theory](../Relevant%20theory/multi_ik_joint_margin/README.md) · [Singularity metrics](../Relevant%20theory/Singularity/README.md).

**Illustration source:** [generate_figures.py](examples/generate_figures.py). Run `python3 examples/generate_figures.py` from this folder to regenerate the four new SVGs using only the Python standard library.
